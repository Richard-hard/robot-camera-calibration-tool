#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
ROS2 chessboard hand-eye calibration helper.

Transform convention:
  T_parent_child maps points from child frame into parent frame.

Supported modes:
  eye-in-hand:
    Camera is mounted on the selected hand / gripper.
    Samples use T_base_gripper and T_camera_target.
    Result is T_gripper_camera.

  eye-to-hand:
    Camera is fixed in the robot base/world, and the calibration target moves
    with the selected hand / gripper.
    Samples use T_base_gripper and T_camera_target.
    Result is T_base_camera.

The script keeps left and right hand datasets separated with --arm and
--gripper-frame. OpenCV's hand-eye solvers are used for the actual solve; this
script focuses on collecting clean samples, applying consistent frame
directions, rejecting outliers, and producing a quality report.
"""

from __future__ import annotations

import argparse
import datetime as _dt
import math
import random
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np
import yaml


SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_OUTPUT_DIR = SCRIPT_DIR / "output"
DEFAULT_DATASET = DEFAULT_OUTPUT_DIR / "handeye_samples.yaml"
DEFAULT_RESULT = DEFAULT_OUTPUT_DIR / "handeye_result.yaml"

DEFAULT_BASE_FRAME = "base_link"
DEFAULT_CAMERA_FRAME = "camera_color_optical_frame"
DEFAULT_TARGET_FRAME = "calibration_target"
DEFAULT_IMAGE_TOPIC = "/camera/color/image_raw"
DEFAULT_CAMERA_INFO_TOPIC = "/camera/color/camera_info"
DEFAULT_BOARD_COLS = 9
DEFAULT_BOARD_ROWS = 6
DEFAULT_SQUARE_SIZE_M = 0.025
DEFAULT_MIN_BOARD_AREA_PX = 1200.0
DEFAULT_MAX_PNP_RMS_PX = 1.0
DEFAULT_CAPTURE_SAMPLES = 18
DEFAULT_SAMPLE_PERIOD_SEC = 0.5
DEFAULT_FRAMES_PER_POSE = 5
DEFAULT_FRAME_PERIOD_SEC = 0.08
DEFAULT_ROS_WAIT_SEC = 20.0
DEFAULT_TARGET_TRANSLATION_ACCURACY_M = 0.002
DEFAULT_TARGET_ROTATION_ACCURACY_DEG = 0.25
DEFAULT_MAX_CAMERA_JITTER_M = 0.0015
DEFAULT_MAX_CAMERA_JITTER_DEG = 0.15
DEFAULT_MAX_ROBOT_JITTER_M = 0.0005
DEFAULT_MAX_ROBOT_JITTER_DEG = 0.05
DEFAULT_BOOTSTRAP_ITERATIONS = 100

HAND_EYE_METHODS: Dict[str, int] = {
    "tsai": cv2.CALIB_HAND_EYE_TSAI,
    "park": cv2.CALIB_HAND_EYE_PARK,
    "horaud": cv2.CALIB_HAND_EYE_HORAUD,
    "andreff": cv2.CALIB_HAND_EYE_ANDREFF,
    "daniilidis": cv2.CALIB_HAND_EYE_DANIILIDIS,
}


@dataclass
class HandEyeSample:
    name: str
    arm: str
    mode: str
    base_to_gripper: np.ndarray
    camera_to_target: np.ndarray
    pnp_rms_px: float
    board_area_px: float
    image_path: str = ""
    debug_image_path: str = ""
    stamp: str = ""


@dataclass
class SolveResult:
    method: str
    transform: np.ndarray
    used_samples: List[HandEyeSample]
    rejected_samples: List[Dict[str, Any]]
    residuals: List[Dict[str, Any]]
    score: float
    warnings: List[str]
    status: str


def now_iso() -> str:
    return _dt.datetime.now().astimezone().isoformat(timespec="seconds")


def as_float_list(values: Any, expected: Optional[int] = None, label: str = "values") -> List[float]:
    if values is None:
        result: List[float] = []
    elif isinstance(values, str):
        result = [float(item) for item in values.replace(",", " ").split() if item]
    else:
        result = [float(item) for item in values]
    if expected is not None and len(result) != expected:
        raise ValueError(f"{label} must contain {expected} values, got {len(result)}")
    return result


def default_gripper_frame(arm: str) -> str:
    if arm == "left":
        return "left_link3"
    if arm == "right":
        return "right_link3"
    raise ValueError(f"unsupported arm: {arm}")


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=np.float64)
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float64)
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return rz @ ry @ rx


def matrix_to_rpy(rotation: np.ndarray) -> np.ndarray:
    r = np.asarray(rotation, dtype=np.float64).reshape(3, 3)
    sy = math.hypot(float(r[0, 0]), float(r[1, 0]))
    if sy > 1e-9:
        roll = math.atan2(float(r[2, 1]), float(r[2, 2]))
        pitch = math.atan2(float(-r[2, 0]), sy)
        yaw = math.atan2(float(r[1, 0]), float(r[0, 0]))
    else:
        roll = math.atan2(float(-r[1, 2]), float(r[1, 1]))
        pitch = math.atan2(float(-r[2, 0]), sy)
        yaw = 0.0
    return np.array([roll, pitch, yaw], dtype=np.float64)


def quat_xyzw_to_matrix(quat: Sequence[float]) -> np.ndarray:
    x, y, z, w = as_float_list(quat, 4, "quaternion_xyzw")
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        raise ValueError("quaternion norm is zero")
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def matrix_to_quat_xyzw(rotation: np.ndarray) -> np.ndarray:
    r = np.asarray(rotation, dtype=np.float64).reshape(3, 3)
    trace = float(np.trace(r))
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        qw = 0.25 * s
        qx = (r[2, 1] - r[1, 2]) / s
        qy = (r[0, 2] - r[2, 0]) / s
        qz = (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(1.0 + float(r[0, 0] - r[1, 1] - r[2, 2])) * 2.0
        qw = (r[2, 1] - r[1, 2]) / s
        qx = 0.25 * s
        qy = (r[0, 1] + r[1, 0]) / s
        qz = (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = math.sqrt(1.0 + float(r[1, 1] - r[0, 0] - r[2, 2])) * 2.0
        qw = (r[0, 2] - r[2, 0]) / s
        qx = (r[0, 1] + r[1, 0]) / s
        qy = 0.25 * s
        qz = (r[1, 2] + r[2, 1]) / s
    else:
        s = math.sqrt(1.0 + float(r[2, 2] - r[0, 0] - r[1, 1])) * 2.0
        qw = (r[1, 0] - r[0, 1]) / s
        qx = (r[0, 2] + r[2, 0]) / s
        qy = (r[1, 2] + r[2, 1]) / s
        qz = 0.25 * s
    quat = np.array([qx, qy, qz, qw], dtype=np.float64)
    return quat / np.linalg.norm(quat)


def make_transform(rotation: np.ndarray, translation: Sequence[float]) -> np.ndarray:
    t = np.eye(4, dtype=np.float64)
    t[:3, :3] = np.asarray(rotation, dtype=np.float64).reshape(3, 3)
    t[:3, 3] = np.asarray(translation, dtype=np.float64).reshape(3)
    return t


def invert_transform(transform: np.ndarray) -> np.ndarray:
    src = np.asarray(transform, dtype=np.float64).reshape(4, 4)
    dst = np.eye(4, dtype=np.float64)
    dst[:3, :3] = src[:3, :3].T
    dst[:3, 3] = -src[:3, :3].T @ src[:3, 3]
    return dst


def transform_distance(a: np.ndarray, b: np.ndarray) -> Tuple[float, float]:
    ta = np.asarray(a, dtype=np.float64).reshape(4, 4)
    tb = np.asarray(b, dtype=np.float64).reshape(4, 4)
    trans = float(np.linalg.norm(ta[:3, 3] - tb[:3, 3]))
    rot_delta = ta[:3, :3].T @ tb[:3, :3]
    cos_angle = max(-1.0, min(1.0, (float(np.trace(rot_delta)) - 1.0) * 0.5))
    return trans, math.degrees(math.acos(cos_angle))


def transform_to_node(transform: np.ndarray, parent: str = "", child: str = "") -> Dict[str, Any]:
    t = np.asarray(transform, dtype=np.float64).reshape(4, 4)
    rpy = matrix_to_rpy(t[:3, :3])
    quat = matrix_to_quat_xyzw(t[:3, :3])
    node: Dict[str, Any] = {
        "xyz_m": [float(v) for v in t[:3, 3]],
        "rpy_rad": [float(v) for v in rpy],
        "quaternion_xyzw": [float(v) for v in quat],
        "matrix_4x4": [[float(v) for v in row] for row in t],
    }
    if parent:
        node["parent_frame"] = parent
    if child:
        node["child_frame"] = child
    return node


def parse_transform_node(node: Any, label: str) -> np.ndarray:
    if not isinstance(node, dict):
        raise ValueError(f"{label} must be a mapping")
    matrix = node.get("matrix_4x4", node.get("matrix"))
    if matrix is not None:
        arr = np.asarray(matrix, dtype=np.float64)
        if arr.size != 16:
            raise ValueError(f"{label}.matrix_4x4 must contain 16 values")
        return arr.reshape(4, 4)
    xyz = node.get("xyz_m", node.get("xyz", node.get("translation")))
    if xyz is None:
        raise ValueError(f"{label} must contain matrix_4x4 or xyz_m")
    xyz_values = as_float_list(xyz, 3, f"{label}.xyz_m")
    quat = node.get("quaternion_xyzw", node.get("quat_xyzw"))
    if quat is not None:
        return make_transform(quat_xyzw_to_matrix(quat), xyz_values)
    rpy = as_float_list(node.get("rpy_rad", node.get("rpy", [0.0, 0.0, 0.0])), 3, f"{label}.rpy_rad")
    return make_transform(rpy_to_matrix(rpy[0], rpy[1], rpy[2]), xyz_values)


def format_static_tf_command(transform: np.ndarray, parent: str, child: str) -> str:
    t = np.asarray(transform, dtype=np.float64).reshape(4, 4)
    qx, qy, qz, qw = matrix_to_quat_xyzw(t[:3, :3])
    x, y, z = t[:3, 3]
    return (
        "ros2 run tf2_ros static_transform_publisher "
        f"{x:.9f} {y:.9f} {z:.9f} {qx:.9f} {qy:.9f} {qz:.9f} {qw:.9f} {parent} {child}"
    )


def board_object_points(cols: int, rows: int, square_size_m: float, corner_order: str) -> np.ndarray:
    points = np.zeros((rows * cols, 3), np.float64)
    grid = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2)
    points[:, :2] = grid * float(square_size_m)
    if corner_order == "rotate180":
        points = points[::-1].copy()
    elif corner_order != "normal":
        raise ValueError(f"unsupported corner_order: {corner_order}")
    return points


def detect_chessboard(
    image_bgr: np.ndarray,
    cols: int,
    rows: int,
) -> Tuple[bool, Optional[np.ndarray], float, str]:
    gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY)
    pattern_size = (int(cols), int(rows))
    detector = "findChessboardCorners"
    corners: Optional[np.ndarray] = None
    ok = False
    if hasattr(cv2, "findChessboardCornersSB"):
        flags_sb = cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY | cv2.CALIB_CB_NORMALIZE_IMAGE
        ok, corners = cv2.findChessboardCornersSB(gray, pattern_size, flags_sb)
        detector = "findChessboardCornersSB"
    if not ok:
        flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
        ok, corners = cv2.findChessboardCorners(gray, pattern_size, flags)
        detector = "findChessboardCorners"
        if ok and corners is not None:
            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 80, 1e-4)
            corners = cv2.cornerSubPix(gray, corners, (7, 7), (-1, -1), criteria)
    if not ok or corners is None:
        return False, None, 0.0, detector
    pts = corners.reshape(-1, 2)
    hull = cv2.convexHull(pts.astype(np.float32))
    area = float(abs(cv2.contourArea(hull)))
    return True, pts.astype(np.float64), area, detector


def reprojection_rms(
    object_points: np.ndarray,
    image_points: np.ndarray,
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
    rvec: np.ndarray,
    tvec: np.ndarray,
) -> float:
    projected, _ = cv2.projectPoints(object_points, rvec, tvec, camera_matrix, dist_coeffs)
    err = projected.reshape(-1, 2) - image_points.reshape(-1, 2)
    return float(math.sqrt(np.mean(np.sum(err * err, axis=1))))


def refine_pnp_candidate(
    object_points: np.ndarray,
    image_points: np.ndarray,
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
    rvec: np.ndarray,
    tvec: np.ndarray,
) -> Tuple[np.ndarray, np.ndarray, bool]:
    if not hasattr(cv2, "solvePnPRefineLM"):
        return rvec, tvec, False
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 60, 1e-10)
    try:
        refined_rvec, refined_tvec = cv2.solvePnPRefineLM(
            object_points,
            image_points,
            camera_matrix,
            dist_coeffs,
            rvec.copy(),
            tvec.copy(),
            criteria=criteria,
        )
        return refined_rvec, refined_tvec, True
    except Exception:
        return rvec, tvec, False


def collect_pnp_candidates(
    object_points: np.ndarray,
    image_points: np.ndarray,
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
) -> List[Tuple[str, np.ndarray, np.ndarray]]:
    candidates: List[Tuple[str, np.ndarray, np.ndarray]] = []
    if hasattr(cv2, "solvePnPGeneric") and hasattr(cv2, "SOLVEPNP_IPPE"):
        try:
            result = cv2.solvePnPGeneric(
                object_points,
                image_points,
                camera_matrix,
                dist_coeffs,
                flags=cv2.SOLVEPNP_IPPE,
            )
            if len(result) >= 3 and bool(result[0]):
                for rvec, tvec in zip(result[1], result[2]):
                    candidates.append(("SOLVEPNP_IPPE", np.asarray(rvec, dtype=np.float64), np.asarray(tvec, dtype=np.float64)))
        except Exception:
            pass
    for method_name, method_flag in (
        ("SOLVEPNP_SQPNP", getattr(cv2, "SOLVEPNP_SQPNP", None)),
        ("SOLVEPNP_ITERATIVE", cv2.SOLVEPNP_ITERATIVE),
    ):
        if method_flag is None:
            continue
        try:
            ok, rvec, tvec = cv2.solvePnP(object_points, image_points, camera_matrix, dist_coeffs, flags=method_flag)
            if ok:
                candidates.append((method_name, np.asarray(rvec, dtype=np.float64), np.asarray(tvec, dtype=np.float64)))
        except Exception:
            pass
    return candidates


def solve_chessboard_pnp(
    image_bgr: np.ndarray,
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
    cols: int,
    rows: int,
    square_size_m: float,
    corner_order: str,
    min_board_area_px: float,
    max_pnp_rms_px: float,
) -> Tuple[np.ndarray, Dict[str, Any], np.ndarray]:
    ok, corners, board_area, detector = detect_chessboard(image_bgr, cols, rows)
    if not ok or corners is None:
        raise RuntimeError("chessboard not detected")
    if board_area < min_board_area_px:
        raise RuntimeError(f"chessboard area too small: {board_area:.1f}px")
    obj = board_object_points(cols, rows, square_size_m, corner_order)
    candidates = collect_pnp_candidates(obj, corners, camera_matrix, dist_coeffs)
    if not candidates:
        raise RuntimeError("solvePnP failed")
    scored: List[Tuple[float, bool, str, np.ndarray, np.ndarray, bool]] = []
    for method_name, rvec, tvec in candidates:
        refined_rvec, refined_tvec, refined = refine_pnp_candidate(obj, corners, camera_matrix, dist_coeffs, rvec, tvec)
        rms_value = reprojection_rms(obj, corners, camera_matrix, dist_coeffs, refined_rvec, refined_tvec)
        positive_depth = bool(float(refined_tvec.reshape(3)[2]) > 0.0)
        scored.append((rms_value, positive_depth, method_name, refined_rvec, refined_tvec, refined))
    positive = [item for item in scored if item[1]]
    selected = min(positive or scored, key=lambda item: item[0])
    rms, _positive_depth, method_name, rvec, tvec, refined = selected
    if rms > max_pnp_rms_px:
        raise RuntimeError(f"PnP RMS too high: {rms:.3f}px")
    rot, _ = cv2.Rodrigues(rvec)
    camera_to_target = make_transform(rot, tvec.reshape(3))
    meta = {
        "detector": detector,
        "pnp_method": f"{method_name}+LM" if refined else method_name,
        "candidate_count": int(len(scored)),
        "rms_px": rms,
        "board_area_px": board_area,
        "corner_count": int(corners.shape[0]),
    }
    return camera_to_target, meta, corners


def draw_debug_image(image_bgr: np.ndarray, corners: np.ndarray, cols: int, rows: int) -> np.ndarray:
    debug = image_bgr.copy()
    cv2.drawChessboardCorners(debug, (cols, rows), corners.reshape(-1, 1, 2).astype(np.float32), True)
    return debug


def image_msg_to_bgr(msg: Any) -> np.ndarray:
    encoding = str(msg.encoding).lower()
    height = int(msg.height)
    width = int(msg.width)
    step = int(msg.step)
    data = np.frombuffer(msg.data, dtype=np.uint8)
    if encoding in ("bgr8", "rgb8"):
        row = data.reshape(height, step)[:, : width * 3]
        image = row.reshape(height, width, 3)
        if encoding == "rgb8":
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        return image.copy()
    if encoding in ("bgra8", "rgba8"):
        row = data.reshape(height, step)[:, : width * 4]
        image4 = row.reshape(height, width, 4)
        code = cv2.COLOR_BGRA2BGR if encoding == "bgra8" else cv2.COLOR_RGBA2BGR
        return cv2.cvtColor(image4, code)
    if encoding in ("mono8", "8uc1"):
        row = data.reshape(height, step)[:, :width]
        return cv2.cvtColor(row.reshape(height, width), cv2.COLOR_GRAY2BGR)
    raise ValueError(f"unsupported image encoding: {msg.encoding}")


def camera_info_to_intrinsics(msg: Any) -> Dict[str, Any]:
    k = [float(v) for v in msg.k]
    d = [float(v) for v in msg.d]
    camera_matrix = np.array(k, dtype=np.float64).reshape(3, 3)
    return {
        "width": int(msg.width),
        "height": int(msg.height),
        "K": k,
        "D": d,
        "distortion_model": str(msg.distortion_model),
        "camera_matrix": {"rows": 3, "cols": 3, "data": k},
        "distortion_coefficients": {"rows": 1, "cols": len(d), "data": d},
        "fx": float(camera_matrix[0, 0]),
        "fy": float(camera_matrix[1, 1]),
        "cx": float(camera_matrix[0, 2]),
        "cy": float(camera_matrix[1, 2]),
    }


def intrinsics_from_node(node: Dict[str, Any]) -> Tuple[np.ndarray, np.ndarray]:
    if "K" in node:
        k = np.asarray(node["K"], dtype=np.float64).reshape(3, 3)
    elif "camera_matrix" in node:
        matrix_node = node["camera_matrix"]
        data = matrix_node["data"] if isinstance(matrix_node, dict) else matrix_node
        k = np.asarray(data, dtype=np.float64).reshape(3, 3)
    elif all(key in node for key in ("fx", "fy", "cx", "cy")):
        k = np.array(
            [[float(node["fx"]), 0.0, float(node["cx"])], [0.0, float(node["fy"]), float(node["cy"])], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        )
    else:
        raise ValueError("intrinsics must contain K/camera_matrix or fx/fy/cx/cy")
    if "D" in node:
        d = np.asarray(node["D"], dtype=np.float64).reshape(-1)
    elif "distortion_coefficients" in node:
        dist_node = node["distortion_coefficients"]
        data = dist_node["data"] if isinstance(dist_node, dict) else dist_node
        d = np.asarray(data, dtype=np.float64).reshape(-1)
    else:
        d = np.zeros(5, dtype=np.float64)
    return k, d


def transform_stamped_to_matrix(msg: Any) -> np.ndarray:
    tr = msg.transform.translation
    qr = msg.transform.rotation
    return make_transform(quat_xyzw_to_matrix([qr.x, qr.y, qr.z, qr.w]), [tr.x, tr.y, tr.z])


class CaptureNode:
    def __init__(self, args: argparse.Namespace) -> None:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import CameraInfo, Image
        import tf2_ros

        class _Node(Node):
            pass

        self.rclpy = rclpy
        self.node = _Node("handeye_calib_capture")
        qos = QoSProfile(depth=10)
        qos.durability = DurabilityPolicy.VOLATILE
        if args.camera_qos == "reliable":
            qos.reliability = ReliabilityPolicy.RELIABLE
        else:
            qos.reliability = ReliabilityPolicy.BEST_EFFORT
        self.lock = threading.Lock()
        self.image_msg: Any = None
        self.camera_info_msg: Any = None
        self.node.create_subscription(Image, args.image_topic, self._image_cb, qos)
        self.node.create_subscription(CameraInfo, args.camera_info_topic, self._camera_info_cb, qos)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self.node)

    def _image_cb(self, msg: Any) -> None:
        with self.lock:
            self.image_msg = msg

    def _camera_info_cb(self, msg: Any) -> None:
        with self.lock:
            self.camera_info_msg = msg

    def snapshot(self) -> Tuple[Any, Any]:
        with self.lock:
            return self.image_msg, self.camera_info_msg

    def lookup_transform(
        self,
        target_frame: str,
        source_frame: str,
        timeout_sec: float,
        stamp_msg: Optional[Any] = None,
        time_mode: str = "image_stamp",
    ) -> np.ndarray:
        import rclpy

        timeout = rclpy.duration.Duration(seconds=float(timeout_sec))
        if time_mode == "latest":
            stamp = rclpy.time.Time()
            msg = self.tf_buffer.lookup_transform(target_frame, source_frame, stamp, timeout=timeout)
            return transform_stamped_to_matrix(msg)
        stamp = rclpy.time.Time.from_msg(stamp_msg) if stamp_msg is not None else rclpy.time.Time()
        try:
            msg = self.tf_buffer.lookup_transform(target_frame, source_frame, stamp, timeout=timeout)
        except Exception:
            if time_mode != "image_stamp_or_latest":
                raise
            msg = self.tf_buffer.lookup_transform(target_frame, source_frame, rclpy.time.Time(), timeout=timeout)
        return transform_stamped_to_matrix(msg)


def load_dataset(path: Path) -> Dict[str, Any]:
    if not path.exists():
        return {}
    with path.open("r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    if not isinstance(data, dict):
        raise ValueError(f"dataset must be a mapping: {path}")
    return data


def save_yaml(data: Dict[str, Any], path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as handle:
        yaml.safe_dump(data, handle, allow_unicode=False, sort_keys=False)


def assert_dataset_matches_capture_args(dataset: Dict[str, Any], args: argparse.Namespace) -> None:
    frames = dataset.get("frames", {}) or {}
    board = dataset.get("board", {}) or {}
    checks = {
        "frames.base_frame": (frames.get("base_frame"), args.base_frame),
        "frames.gripper_frame": (frames.get("gripper_frame"), args.gripper_frame),
        "frames.camera_frame": (frames.get("camera_frame"), args.camera_frame),
        "frames.target_frame": (frames.get("target_frame"), args.target_frame),
        "board.cols": (board.get("cols"), int(args.board_cols)),
        "board.rows": (board.get("rows"), int(args.board_rows)),
        "board.square_size_m": (board.get("square_size_m"), float(args.square_size_m)),
        "board.corner_order": (board.get("corner_order"), args.corner_order),
    }
    for label, (existing, requested) in checks.items():
        if existing != requested:
            raise ValueError(f"existing dataset {label}={existing!r}, requested {requested!r}; use a new dataset path")


def median_transform(transforms: Sequence[np.ndarray]) -> np.ndarray:
    if not transforms:
        raise ValueError("no transforms")
    translations = np.asarray([t[:3, 3] for t in transforms], dtype=np.float64)
    median_translation = np.median(translations, axis=0)
    quats = [matrix_to_quat_xyzw(t[:3, :3]) for t in transforms]
    ref = quats[0]
    qsum = np.zeros(4, dtype=np.float64)
    for quat in quats:
        q = quat.copy()
        if float(np.dot(q, ref)) < 0.0:
            q = -q
        qsum += q
    qsum /= np.linalg.norm(qsum)
    return make_transform(quat_xyzw_to_matrix(qsum), median_translation)


def stats(values: Sequence[float]) -> Dict[str, float]:
    vals = np.asarray([float(v) for v in values if np.isfinite(v)], dtype=np.float64)
    if vals.size == 0:
        return {"min": float("nan"), "median": float("nan"), "mean": float("nan"), "p95": float("nan"), "max": float("nan")}
    return {
        "min": float(np.min(vals)),
        "median": float(np.median(vals)),
        "mean": float(np.mean(vals)),
        "p95": float(np.percentile(vals, 95)),
        "max": float(np.max(vals)),
    }


def transform_jitter(transforms: Sequence[np.ndarray], reference: np.ndarray) -> Dict[str, Any]:
    residuals = [transform_distance(transform, reference) for transform in transforms]
    return {
        "translation_m": stats([item[0] for item in residuals]),
        "rotation_deg": stats([item[1] for item in residuals]),
    }


def jitter_exceeds(jitter: Dict[str, Any], max_translation_m: float, max_rotation_deg: float) -> bool:
    return (
        float(jitter["translation_m"]["max"]) > float(max_translation_m)
        or float(jitter["rotation_deg"]["max"]) > float(max_rotation_deg)
    )


def capture_one_subframe(
    cap: CaptureNode,
    args: argparse.Namespace,
) -> Tuple[np.ndarray, np.ndarray, Dict[str, Any], np.ndarray, np.ndarray, Dict[str, Any]]:
    image_msg, info_msg = cap.snapshot()
    if image_msg is None or info_msg is None:
        raise RuntimeError("missing image or camera_info")
    image_bgr = image_msg_to_bgr(image_msg)
    intrinsics_node = camera_info_to_intrinsics(info_msg)
    camera_matrix, dist_coeffs = intrinsics_from_node(intrinsics_node)
    base_to_gripper = cap.lookup_transform(
        args.base_frame,
        args.gripper_frame,
        args.tf_timeout_sec,
        getattr(image_msg.header, "stamp", None),
        args.tf_time_mode,
    )
    camera_to_target, pnp_meta, corners = solve_chessboard_pnp(
        image_bgr,
        camera_matrix,
        dist_coeffs,
        args.board_cols,
        args.board_rows,
        args.square_size_m,
        args.corner_order,
        args.min_board_area_px,
        args.max_pnp_rms_px,
    )
    return base_to_gripper, camera_to_target, pnp_meta, corners, image_bgr, intrinsics_node


def run_capture(args: argparse.Namespace) -> int:
    import rclpy

    args.output_dataset = Path(args.output_dataset).expanduser().resolve()
    if args.gripper_frame is None:
        args.gripper_frame = default_gripper_frame(args.arm)
    if int(args.frames_per_pose) < 1:
        raise ValueError("--frames-per-pose must be >= 1")
    if float(args.frame_period_sec) < 0.0:
        raise ValueError("--frame-period-sec must be >= 0")
    for label in ("max_camera_jitter_m", "max_camera_jitter_deg", "max_robot_jitter_m", "max_robot_jitter_deg"):
        if float(getattr(args, label)) < 0.0:
            raise ValueError(f"--{label.replace('_', '-')} must be >= 0")

    dataset = load_dataset(args.output_dataset)
    if not dataset:
        dataset = {
            "schema": "dpsk_handeye_calib_dataset/v1",
            "created_at": now_iso(),
            "updated_at": now_iso(),
            "arm": args.arm,
            "mode": args.mode,
            "frames": {
                "base_frame": args.base_frame,
                "gripper_frame": args.gripper_frame,
                "camera_frame": args.camera_frame,
                "target_frame": args.target_frame,
            },
            "board": {
                "cols": int(args.board_cols),
                "rows": int(args.board_rows),
                "square_size_m": float(args.square_size_m),
                "corner_order": args.corner_order,
            },
            "capture": {
                "image_topic": args.image_topic,
                "camera_info_topic": args.camera_info_topic,
                "camera_qos": args.camera_qos,
                "frames_per_pose": int(args.frames_per_pose),
                "frame_period_sec": float(args.frame_period_sec),
                "tf_time_mode": args.tf_time_mode,
                "max_camera_jitter_m": float(args.max_camera_jitter_m),
                "max_camera_jitter_deg": float(args.max_camera_jitter_deg),
                "max_robot_jitter_m": float(args.max_robot_jitter_m),
                "max_robot_jitter_deg": float(args.max_robot_jitter_deg),
            },
            "samples": [],
        }
    elif dataset.get("arm") != args.arm or dataset.get("mode") != args.mode:
        raise ValueError(
            f"dataset arm/mode is {dataset.get('arm')}/{dataset.get('mode')}, "
            f"but requested {args.arm}/{args.mode}"
        )
    else:
        assert_dataset_matches_capture_args(dataset, args)

    rclpy.init()
    cap = CaptureNode(args)
    spin_thread = threading.Thread(target=rclpy.spin, args=(cap.node,), daemon=True)
    spin_thread.start()
    try:
        print(f"waiting for image and camera_info: {args.image_topic}, {args.camera_info_topic}", flush=True)
        deadline = time.time() + float(args.ros_wait_sec)
        while time.time() < deadline:
            image_msg, info_msg = cap.snapshot()
            if image_msg is not None and info_msg is not None:
                break
            time.sleep(0.05)
        else:
            raise RuntimeError("timeout waiting for image/camera_info")

        image_dir = args.output_dataset.parent / "images"
        debug_dir = args.output_dataset.parent / "debug"
        image_dir.mkdir(parents=True, exist_ok=True)
        if args.debug_images:
            debug_dir.mkdir(parents=True, exist_ok=True)

        accepted = 0
        while accepted < int(args.samples):
            if args.auto:
                time.sleep(float(args.sample_period_sec))
            else:
                input(f"[{accepted + 1}/{args.samples}] Move {args.arm} hand to a stable pose, then press Enter...")

            subframes: List[Tuple[np.ndarray, np.ndarray, Dict[str, Any], np.ndarray, np.ndarray, Dict[str, Any]]] = []
            attempts = max(int(args.frames_per_pose) * 2, int(args.frames_per_pose))
            for attempt in range(attempts):
                try:
                    subframes.append(capture_one_subframe(cap, args))
                    if len(subframes) >= int(args.frames_per_pose):
                        break
                except Exception as exc:
                    if attempt == attempts - 1 and not subframes:
                        print(f"skip: {exc}", flush=True)
                time.sleep(float(args.frame_period_sec))

            if not subframes:
                continue

            base_transforms = [item[0] for item in subframes]
            camera_transforms = [item[1] for item in subframes]
            pnp_metas = [item[2] for item in subframes]
            best_index = int(np.argmin([float(meta["rms_px"]) for meta in pnp_metas]))
            pnp_rms_values = [float(meta["rms_px"]) for meta in pnp_metas]
            board_area_values = [float(meta["board_area_px"]) for meta in pnp_metas]
            base_to_gripper = median_transform(base_transforms)
            camera_to_target = median_transform(camera_transforms)
            base_jitter = transform_jitter(base_transforms, base_to_gripper)
            camera_jitter = transform_jitter(camera_transforms, camera_to_target)
            pnp_meta = {
                "detector": str(pnp_metas[best_index].get("detector", "")),
                "pnp_method": str(pnp_metas[best_index].get("pnp_method", "")),
                "rms_px": float(np.median(pnp_rms_values)),
                "board_area_px": float(np.median(board_area_values)),
                "corner_count": int(pnp_metas[best_index].get("corner_count", 0)),
                "subframe_count": int(len(subframes)),
                "rms_px_stats": stats(pnp_rms_values),
                "board_area_px_stats": stats(board_area_values),
                "base_to_gripper_jitter": base_jitter,
                "camera_to_target_jitter": camera_jitter,
            }
            if jitter_exceeds(base_jitter, args.max_robot_jitter_m, args.max_robot_jitter_deg):
                print(
                    "skip: robot TF jitter too high "
                    f"max={base_jitter['translation_m']['max']:.6f}m/"
                    f"{base_jitter['rotation_deg']['max']:.6f}deg",
                    flush=True,
                )
                continue
            if jitter_exceeds(camera_jitter, args.max_camera_jitter_m, args.max_camera_jitter_deg):
                print(
                    "skip: camera target PnP jitter too high "
                    f"max={camera_jitter['translation_m']['max']:.6f}m/"
                    f"{camera_jitter['rotation_deg']['max']:.6f}deg",
                    flush=True,
                )
                continue
            corners = subframes[best_index][3]
            image_bgr = subframes[best_index][4]
            intrinsics_node = subframes[best_index][5]
            if len(subframes) < int(args.frames_per_pose):
                print(f"warning: accepted only {len(subframes)}/{args.frames_per_pose} subframes for this pose", flush=True)

            sample_index = len(dataset.get("samples", [])) + 1
            sample_name = f"{args.arm}_{args.mode}_{sample_index:04d}"
            image_path = image_dir / f"{sample_name}.png"
            cv2.imwrite(str(image_path), image_bgr)
            debug_path = ""
            if args.debug_images:
                dbg = draw_debug_image(image_bgr, corners, args.board_cols, args.board_rows)
                debug_file = debug_dir / f"{sample_name}_debug.png"
                cv2.imwrite(str(debug_file), dbg)
                debug_path = str(debug_file)

            dataset["intrinsics"] = intrinsics_node
            dataset["updated_at"] = now_iso()
            dataset.setdefault("samples", []).append(
                {
                    "name": sample_name,
                    "stamp": now_iso(),
                    "arm": args.arm,
                    "mode": args.mode,
                    "image_path": str(image_path),
                    "debug_image_path": debug_path,
                    "base_to_gripper": transform_to_node(base_to_gripper, args.base_frame, args.gripper_frame),
                    "camera_to_target": transform_to_node(camera_to_target, args.camera_frame, args.target_frame),
                    "pnp": pnp_meta,
                }
            )
            save_yaml(dataset, args.output_dataset)
            accepted += 1
            print(
                f"accepted {sample_name}: pnp_rms={pnp_meta['rms_px']:.3f}px "
                f"board_area={pnp_meta['board_area_px']:.1f}px "
                f"subframes={pnp_meta['subframe_count']}",
                flush=True,
            )
    finally:
        cap.node.destroy_node()
        rclpy.shutdown()
        spin_thread.join(timeout=1.0)

    print(f"dataset saved: {args.output_dataset}", flush=True)
    return 0


def samples_from_dataset(data: Dict[str, Any], arm: str, mode: str) -> List[HandEyeSample]:
    samples: List[HandEyeSample] = []
    for raw in data.get("samples", []):
        if str(raw.get("arm", data.get("arm", ""))) != arm:
            continue
        if str(raw.get("mode", data.get("mode", ""))) != mode:
            continue
        pnp = raw.get("pnp", {}) or {}
        samples.append(
            HandEyeSample(
                name=str(raw.get("name", f"sample_{len(samples) + 1:04d}")),
                arm=arm,
                mode=mode,
                base_to_gripper=parse_transform_node(raw["base_to_gripper"], "base_to_gripper"),
                camera_to_target=parse_transform_node(raw["camera_to_target"], "camera_to_target"),
                pnp_rms_px=float(pnp.get("rms_px", raw.get("pnp_rms_px", float("nan")))),
                board_area_px=float(pnp.get("board_area_px", raw.get("board_area_px", float("nan")))),
                image_path=str(raw.get("image_path", "")),
                debug_image_path=str(raw.get("debug_image_path", "")),
                stamp=str(raw.get("stamp", "")),
            )
        )
    return samples


def handeye_input_lists(samples: Sequence[HandEyeSample], mode: str) -> Tuple[List[np.ndarray], List[np.ndarray], List[np.ndarray], List[np.ndarray]]:
    r_gripper2base: List[np.ndarray] = []
    t_gripper2base: List[np.ndarray] = []
    r_target2cam: List[np.ndarray] = []
    t_target2cam: List[np.ndarray] = []
    for sample in samples:
        if mode == "eye-in-hand":
            robot_tf = sample.base_to_gripper
        elif mode == "eye-to-hand":
            robot_tf = invert_transform(sample.base_to_gripper)
        else:
            raise ValueError(f"unsupported mode: {mode}")
        r_gripper2base.append(robot_tf[:3, :3].copy())
        t_gripper2base.append(robot_tf[:3, 3].reshape(3, 1).copy())
        r_target2cam.append(sample.camera_to_target[:3, :3].copy())
        t_target2cam.append(sample.camera_to_target[:3, 3].reshape(3, 1).copy())
    return r_gripper2base, t_gripper2base, r_target2cam, t_target2cam


def call_calibrate_handeye(samples: Sequence[HandEyeSample], mode: str, method_name: str) -> np.ndarray:
    if len(samples) < 3:
        raise ValueError("at least 3 samples are required")
    r_g2b, t_g2b, r_t2c, t_t2c = handeye_input_lists(samples, mode)
    rot, trans = cv2.calibrateHandEye(
        r_g2b,
        t_g2b,
        r_t2c,
        t_t2c,
        method=HAND_EYE_METHODS[method_name],
    )
    result = make_transform(np.asarray(rot, dtype=np.float64).reshape(3, 3), np.asarray(trans, dtype=np.float64).reshape(3))
    if not np.all(np.isfinite(result)):
        raise RuntimeError(f"{method_name} returned non-finite result")
    if abs(float(np.linalg.det(result[:3, :3])) - 1.0) > 1e-3:
        raise RuntimeError(f"{method_name} returned invalid rotation determinant")
    return result


def residual_transforms(samples: Sequence[HandEyeSample], mode: str, solved_transform: np.ndarray) -> List[np.ndarray]:
    checks: List[np.ndarray] = []
    for sample in samples:
        if mode == "eye-in-hand":
            # Static target in base: T_base_target = T_base_gripper * T_gripper_camera * T_camera_target.
            checks.append(sample.base_to_gripper @ solved_transform @ sample.camera_to_target)
        elif mode == "eye-to-hand":
            # Moving target on gripper: T_gripper_target should be constant.
            checks.append(invert_transform(sample.base_to_gripper) @ solved_transform @ sample.camera_to_target)
        else:
            raise ValueError(f"unsupported mode: {mode}")
    return checks


def compute_residuals(samples: Sequence[HandEyeSample], mode: str, solved_transform: np.ndarray) -> List[Dict[str, Any]]:
    checks = residual_transforms(samples, mode, solved_transform)
    reference = median_transform(checks)
    residuals: List[Dict[str, Any]] = []
    for sample, check in zip(samples, checks):
        trans_m, rot_deg = transform_distance(check, reference)
        residuals.append(
            {
                "sample": sample.name,
                "translation_error_m": float(trans_m),
                "rotation_error_deg": float(rot_deg),
                "pnp_rms_px": float(sample.pnp_rms_px),
                "board_area_px": float(sample.board_area_px),
            }
        )
    return residuals


def motion_diversity(samples: Sequence[HandEyeSample]) -> Dict[str, Any]:
    translations = np.asarray([s.base_to_gripper[:3, 3] for s in samples], dtype=np.float64)
    pair_trans: List[float] = []
    pair_rot: List[float] = []
    for i in range(len(samples)):
        for j in range(i + 1, len(samples)):
            trans_m, rot_deg = transform_distance(samples[i].base_to_gripper, samples[j].base_to_gripper)
            pair_trans.append(trans_m)
            pair_rot.append(rot_deg)
    return {
        "sample_count": int(len(samples)),
        "translation_span_m": float(np.max(np.linalg.norm(translations - np.mean(translations, axis=0), axis=1))) if len(samples) else 0.0,
        "pairwise_translation_m": stats(pair_trans),
        "pairwise_rotation_deg": stats(pair_rot),
    }


def build_warnings(
    samples: Sequence[HandEyeSample],
    residuals: Sequence[Dict[str, Any]],
    diversity: Dict[str, Any],
    args: argparse.Namespace,
) -> List[str]:
    warnings: List[str] = []
    trans_stats = stats([r["translation_error_m"] for r in residuals])
    rot_stats = stats([r["rotation_error_deg"] for r in residuals])
    pnp_stats = stats([s.pnp_rms_px for s in samples])
    if len(samples) < args.recommended_min_samples:
        warnings.append(f"sample count {len(samples)} < recommended {args.recommended_min_samples}")
    if diversity["pairwise_rotation_deg"]["max"] < args.min_motion_rotation_deg:
        warnings.append(
            f"motion rotation span too small: {diversity['pairwise_rotation_deg']['max']:.3f} deg "
            f"< {args.min_motion_rotation_deg:.3f} deg"
        )
    if diversity["pairwise_translation_m"]["max"] < args.min_motion_translation_m:
        warnings.append(
            f"motion translation span too small: {diversity['pairwise_translation_m']['max']:.4f} m "
            f"< {args.min_motion_translation_m:.4f} m"
        )
    if pnp_stats["median"] > args.warn_pnp_rms_px:
        warnings.append(f"median PnP RMS too high: {pnp_stats['median']:.3f}px > {args.warn_pnp_rms_px:.3f}px")
    if trans_stats["median"] > args.max_validation_translation_m:
        warnings.append(
            f"median residual translation too high: {trans_stats['median']:.4f} m "
            f"> {args.max_validation_translation_m:.4f} m"
        )
    if trans_stats["p95"] > args.max_validation_p95_translation_m:
        warnings.append(
            f"p95 residual translation too high: {trans_stats['p95']:.4f} m "
            f"> {args.max_validation_p95_translation_m:.4f} m"
        )
    if rot_stats["median"] > args.max_validation_rotation_deg:
        warnings.append(
            f"median residual rotation too high: {rot_stats['median']:.3f} deg "
            f"> {args.max_validation_rotation_deg:.3f} deg"
        )
    if rot_stats["p95"] > args.max_validation_p95_rotation_deg:
        warnings.append(
            f"p95 residual rotation too high: {rot_stats['p95']:.3f} deg "
            f"> {args.max_validation_p95_rotation_deg:.3f} deg"
        )
    return warnings


def solve_one_method(samples: Sequence[HandEyeSample], mode: str, method: str, args: argparse.Namespace) -> SolveResult:
    used = list(samples)
    rejected: List[Dict[str, Any]] = []
    result = call_calibrate_handeye(used, mode, method)
    residuals = compute_residuals(used, mode, result)

    if not args.no_outlier_rejection:
        rejected_names = set()
        for round_index in range(max(0, int(args.outlier_rejection_rounds))):
            if len(used) <= args.min_samples:
                break
            kept: List[HandEyeSample] = []
            round_rejected: List[Dict[str, Any]] = []
            for sample, residual in zip(used, residuals):
                if (
                    residual["translation_error_m"] <= args.outlier_translation_m
                    and residual["rotation_error_deg"] <= args.outlier_rotation_deg
                ):
                    kept.append(sample)
                else:
                    round_rejected.append(
                        {
                            "sample": sample.name,
                            "reason": f"residual_outlier_round_{round_index + 1}",
                            "translation_error_m": float(residual["translation_error_m"]),
                            "rotation_error_deg": float(residual["rotation_error_deg"]),
                        }
                    )
            if len(kept) < args.min_samples or len(kept) == len(used):
                break
            for item in round_rejected:
                if item["sample"] not in rejected_names:
                    rejected.append(item)
                    rejected_names.add(item["sample"])
            used = kept
            result = call_calibrate_handeye(used, mode, method)
            residuals = compute_residuals(used, mode, result)

    trans_stats = stats([r["translation_error_m"] for r in residuals])
    rot_stats = stats([r["rotation_error_deg"] for r in residuals])
    diversity = motion_diversity(used)
    warnings = build_warnings(used, residuals, diversity, args)
    score = float(trans_stats["median"] + math.radians(rot_stats["median"]) * 0.05)
    status = "PASS" if not warnings else "WARN"
    return SolveResult(method, result, used, rejected, residuals, score, warnings, status)


def solve_methods(samples: Sequence[HandEyeSample], mode: str, args: argparse.Namespace) -> Tuple[SolveResult, List[Dict[str, Any]]]:
    method_names = list(HAND_EYE_METHODS.keys()) if args.method == "auto" else [args.method]
    all_results: List[SolveResult] = []
    method_reports: List[Dict[str, Any]] = []
    for method in method_names:
        try:
            result = solve_one_method(samples, mode, method, args)
            all_results.append(result)
            method_reports.append(
                {
                    "method": method,
                    "status": result.status,
                    "score": float(result.score),
                    "used_sample_count": len(result.used_samples),
                    "rejected_sample_count": len(result.rejected_samples),
                    "median_translation_error_m": stats([r["translation_error_m"] for r in result.residuals])["median"],
                    "median_rotation_error_deg": stats([r["rotation_error_deg"] for r in result.residuals])["median"],
                    "warnings": result.warnings,
                }
            )
        except Exception as exc:
            method_reports.append({"method": method, "status": "FAIL", "error": str(exc)})
    if not all_results:
        raise RuntimeError(f"all hand-eye methods failed: {method_reports}")
    all_results.sort(key=lambda item: (item.status != "PASS", item.score))
    return all_results[0], method_reports


def leave_one_out(samples: Sequence[HandEyeSample], mode: str, full_transform: np.ndarray, method: str) -> Dict[str, Any]:
    if len(samples) < 5:
        return {"enabled": False, "reason": "need at least 5 samples"}
    trans_errors: List[float] = []
    rot_errors: List[float] = []
    per_sample: List[Dict[str, Any]] = []
    for index, held_out in enumerate(samples):
        subset = [s for i, s in enumerate(samples) if i != index]
        try:
            estimate = call_calibrate_handeye(subset, mode, method)
            trans_m, rot_deg = transform_distance(estimate, full_transform)
            trans_errors.append(trans_m)
            rot_errors.append(rot_deg)
            per_sample.append(
                {
                    "held_out_sample": held_out.name,
                    "translation_delta_m": float(trans_m),
                    "rotation_delta_deg": float(rot_deg),
                }
            )
        except Exception as exc:
            per_sample.append({"held_out_sample": held_out.name, "error": str(exc)})
    return {
        "enabled": True,
        "translation_delta_m": stats(trans_errors),
        "rotation_delta_deg": stats(rot_errors),
        "per_sample": per_sample,
    }


def bootstrap_stability(
    samples: Sequence[HandEyeSample],
    mode: str,
    full_transform: np.ndarray,
    method: str,
    iterations: int,
    min_samples: int,
) -> Dict[str, Any]:
    if iterations <= 0:
        return {"enabled": False}
    if len(samples) <= min_samples:
        return {"enabled": False, "reason": "not enough samples above min_samples"}
    rng = random.Random(20260610)
    subset_size = max(min_samples, int(math.ceil(len(samples) * 0.75)))
    trans_errors: List[float] = []
    rot_errors: List[float] = []
    failures: List[str] = []
    for _ in range(iterations):
        subset = rng.sample(list(samples), subset_size)
        try:
            estimate = call_calibrate_handeye(subset, mode, method)
            trans_m, rot_deg = transform_distance(estimate, full_transform)
            trans_errors.append(trans_m)
            rot_errors.append(rot_deg)
        except Exception as exc:
            failures.append(str(exc))
    return {
        "enabled": True,
        "iterations": int(iterations),
        "subset_size": int(subset_size),
        "successful_iterations": int(len(trans_errors)),
        "failed_iterations": int(len(failures)),
        "translation_delta_m": stats(trans_errors),
        "rotation_delta_deg": stats(rot_errors),
        "failure_examples": failures[:5],
    }


def result_parent_child(mode: str, base_frame: str, gripper_frame: str, camera_frame: str) -> Tuple[str, str]:
    if mode == "eye-in-hand":
        return gripper_frame, camera_frame
    if mode == "eye-to-hand":
        return base_frame, camera_frame
    raise ValueError(f"unsupported mode: {mode}")


def run_solve(args: argparse.Namespace) -> int:
    dataset_path = Path(args.input_dataset).expanduser().resolve()
    output_path = Path(args.output_yaml).expanduser().resolve()
    if args.gripper_frame is None:
        args.gripper_frame = default_gripper_frame(args.arm)
    if args.min_samples < 3:
        raise ValueError("--min-samples must be >= 3")
    if args.bootstrap_iterations < 0:
        raise ValueError("--bootstrap-iterations must be >= 0")
    data = load_dataset(dataset_path)
    samples = samples_from_dataset(data, args.arm, args.mode)
    if len(samples) < args.min_samples:
        raise RuntimeError(f"need at least {args.min_samples} samples for {args.arm}/{args.mode}, got {len(samples)}")

    selected, method_reports = solve_methods(samples, args.mode, args)
    parent_frame, child_frame = result_parent_child(args.mode, args.base_frame, args.gripper_frame, args.camera_frame)
    diversity = motion_diversity(selected.used_samples)
    trans_residual_stats = stats([r["translation_error_m"] for r in selected.residuals])
    rot_residual_stats = stats([r["rotation_error_deg"] for r in selected.residuals])
    pnp_stats = stats([s.pnp_rms_px for s in selected.used_samples])
    loo = leave_one_out(selected.used_samples, args.mode, selected.transform, selected.method) if args.leave_one_out else {"enabled": False}
    bootstrap = bootstrap_stability(
        selected.used_samples,
        args.mode,
        selected.transform,
        selected.method,
        args.bootstrap_iterations,
        args.min_samples,
    )
    warnings = list(selected.warnings)
    if bootstrap.get("enabled"):
        boot_trans = bootstrap["translation_delta_m"]
        boot_rot = bootstrap["rotation_delta_deg"]
        if boot_trans["p95"] > args.max_bootstrap_p95_translation_m:
            warnings.append(
                f"bootstrap p95 translation stability too high: {boot_trans['p95']:.4f} m "
                f"> {args.max_bootstrap_p95_translation_m:.4f} m"
            )
        if boot_rot["p95"] > args.max_bootstrap_p95_rotation_deg:
            warnings.append(
                f"bootstrap p95 rotation stability too high: {boot_rot['p95']:.3f} deg "
                f"> {args.max_bootstrap_p95_rotation_deg:.3f} deg"
            )
    status = "PASS" if not warnings else "WARN"

    output = {
        "schema": "dpsk_handeye_calib_result/v1",
        "created_at": now_iso(),
        "source_dataset": str(dataset_path),
        "arm": args.arm,
        "mode": args.mode,
        "frames": {
            "base_frame": args.base_frame,
            "gripper_frame": args.gripper_frame,
            "camera_frame": args.camera_frame,
            "target_frame": args.target_frame,
        },
        "selected_method": selected.method,
        "status": status,
        "target_translation_accuracy_m": float(args.max_validation_translation_m),
        "warnings": warnings,
        "estimated_transform": transform_to_node(selected.transform, parent_frame, child_frame),
        "static_tf_command": format_static_tf_command(selected.transform, parent_frame, child_frame),
        "quality": {
            "used_sample_count": len(selected.used_samples),
            "rejected_sample_count": len(selected.rejected_samples),
            "translation_residual_m": trans_residual_stats,
            "rotation_residual_deg": rot_residual_stats,
            "pnp_rms_px": pnp_stats,
            "motion_diversity": diversity,
            "leave_one_out": loo,
            "bootstrap": bootstrap,
        },
        "used_samples": [s.name for s in selected.used_samples],
        "rejected_samples": selected.rejected_samples,
        "residuals": selected.residuals,
        "method_reports": method_reports,
        "notes": [
            "For eye-in-hand, estimated_transform is gripper_frame -> camera_frame.",
            "For eye-to-hand, estimated_transform is base_frame -> camera_frame.",
            "Do not merge left/right results; rerun solve with --arm left and --arm right separately.",
        ],
    }
    save_yaml(output, output_path)
    print(f"result saved: {output_path}", flush=True)
    print(f"arm={args.arm} mode={args.mode} method={selected.method} status={status}", flush=True)
    print(
        f"median residual: {trans_residual_stats['median']:.6f} m / "
        f"{rot_residual_stats['median']:.6f} deg",
        flush=True,
    )
    print(f"static tf: {output['static_tf_command']}", flush=True)
    if warnings:
        for warning in warnings:
            print(f"WARNING: {warning}", flush=True)
    return 0


def random_rotation(rng: random.Random, max_angle_rad: float = math.pi) -> np.ndarray:
    axis = np.array([rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-1, 1)], dtype=np.float64)
    axis /= np.linalg.norm(axis)
    angle = rng.uniform(-max_angle_rad, max_angle_rad)
    rvec = axis * angle
    rot, _ = cv2.Rodrigues(rvec.reshape(3, 1))
    return rot


def random_transform(rng: random.Random, trans_scale: float = 0.5, max_angle_rad: float = math.pi) -> np.ndarray:
    rot = random_rotation(rng, max_angle_rad)
    trans = [rng.uniform(-trans_scale, trans_scale) for _ in range(3)]
    return make_transform(rot, trans)


def synthetic_samples(mode: str, count: int = 18) -> Tuple[List[HandEyeSample], np.ndarray]:
    rng = random.Random(42 if mode == "eye-in-hand" else 84)
    samples: List[HandEyeSample] = []
    if mode == "eye-in-hand":
        true_transform = make_transform(rpy_to_matrix(0.21, -0.16, 0.37), [0.045, -0.025, 0.083])
        base_to_target = make_transform(rpy_to_matrix(-0.3, 0.15, 0.8), [0.55, -0.08, 0.38])
        for idx in range(count):
            base_to_gripper = random_transform(rng, trans_scale=0.35, max_angle_rad=1.2)
            camera_to_target = invert_transform(base_to_gripper @ true_transform) @ base_to_target
            samples.append(
                HandEyeSample(
                    name=f"synthetic_{idx:03d}",
                    arm="left",
                    mode=mode,
                    base_to_gripper=base_to_gripper,
                    camera_to_target=camera_to_target,
                    pnp_rms_px=0.1,
                    board_area_px=5000.0,
                )
            )
        return samples, true_transform

    true_transform = make_transform(rpy_to_matrix(-2.25, 0.12, -1.48), [0.09, -0.005, 1.12])
    gripper_to_target = make_transform(rpy_to_matrix(0.12, 0.08, -0.22), [0.04, 0.01, 0.06])
    for idx in range(count):
        base_to_gripper = random_transform(rng, trans_scale=0.35, max_angle_rad=1.2)
        camera_to_target = invert_transform(true_transform) @ base_to_gripper @ gripper_to_target
        samples.append(
            HandEyeSample(
                name=f"synthetic_{idx:03d}",
                arm="right",
                mode=mode,
                base_to_gripper=base_to_gripper,
                camera_to_target=camera_to_target,
                pnp_rms_px=0.1,
                board_area_px=5000.0,
            )
        )
    return samples, true_transform


def run_self_test(_args: argparse.Namespace) -> int:
    test_args = argparse.Namespace(
        method="park",
        min_samples=3,
        no_outlier_rejection=True,
        outlier_translation_m=0.02,
        outlier_rotation_deg=2.0,
        outlier_rejection_rounds=3,
        recommended_min_samples=8,
        min_motion_rotation_deg=10.0,
        min_motion_translation_m=0.02,
        warn_pnp_rms_px=0.5,
        max_validation_translation_m=1e-6,
        max_validation_p95_translation_m=1e-6,
        max_validation_rotation_deg=1e-4,
        max_validation_p95_rotation_deg=1e-4,
    )
    for mode in ("eye-in-hand", "eye-to-hand"):
        samples, expected = synthetic_samples(mode, 18)
        result = solve_one_method(samples, mode, "park", test_args)
        trans_m, rot_deg = transform_distance(result.transform, expected)
        print(f"{mode}: translation_error={trans_m:.9e}m rotation_error={rot_deg:.9e}deg", flush=True)
        if trans_m > 1e-7 or rot_deg > 1e-5:
            raise RuntimeError(f"self-test failed for {mode}")
    print("self-test passed", flush=True)
    return 0


def add_common_args(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--arm", choices=["left", "right"], required=True, help="Calibrate left or right hand separately.")
    parser.add_argument("--mode", choices=["eye-in-hand", "eye-to-hand"], required=True)
    parser.add_argument("--base-frame", default=DEFAULT_BASE_FRAME)
    parser.add_argument("--gripper-frame", default=None, help="Default: left_link3 for left, right_link3 for right.")
    parser.add_argument("--camera-frame", default=DEFAULT_CAMERA_FRAME)
    parser.add_argument("--target-frame", default=DEFAULT_TARGET_FRAME)


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Left/right ROS2 hand-eye calibration.")
    sub = parser.add_subparsers(dest="command", required=True)

    capture = sub.add_parser("capture", help="Capture chessboard PnP and robot TF samples from ROS2.")
    add_common_args(capture)
    capture.add_argument("--output-dataset", default=str(DEFAULT_DATASET))
    capture.add_argument("--samples", type=int, default=DEFAULT_CAPTURE_SAMPLES)
    capture.add_argument("--frames-per-pose", type=int, default=DEFAULT_FRAMES_PER_POSE)
    capture.add_argument("--auto", action="store_true", help="Capture periodically instead of waiting for Enter.")
    capture.add_argument("--sample-period-sec", type=float, default=DEFAULT_SAMPLE_PERIOD_SEC)
    capture.add_argument("--frame-period-sec", type=float, default=DEFAULT_FRAME_PERIOD_SEC)
    capture.add_argument("--tf-time-mode", choices=["image_stamp", "image_stamp_or_latest", "latest"], default="image_stamp")
    capture.add_argument("--max-camera-jitter-m", type=float, default=DEFAULT_MAX_CAMERA_JITTER_M)
    capture.add_argument("--max-camera-jitter-deg", type=float, default=DEFAULT_MAX_CAMERA_JITTER_DEG)
    capture.add_argument("--max-robot-jitter-m", type=float, default=DEFAULT_MAX_ROBOT_JITTER_M)
    capture.add_argument("--max-robot-jitter-deg", type=float, default=DEFAULT_MAX_ROBOT_JITTER_DEG)
    capture.add_argument("--image-topic", default=DEFAULT_IMAGE_TOPIC)
    capture.add_argument("--camera-info-topic", default=DEFAULT_CAMERA_INFO_TOPIC)
    capture.add_argument("--camera-qos", choices=["sensor_data", "reliable"], default="sensor_data")
    capture.add_argument("--ros-wait-sec", type=float, default=DEFAULT_ROS_WAIT_SEC)
    capture.add_argument("--tf-timeout-sec", type=float, default=2.0)
    capture.add_argument("--board-cols", type=int, default=DEFAULT_BOARD_COLS)
    capture.add_argument("--board-rows", type=int, default=DEFAULT_BOARD_ROWS)
    capture.add_argument("--square-size-m", type=float, default=DEFAULT_SQUARE_SIZE_M)
    capture.add_argument("--corner-order", choices=["normal", "rotate180"], default="rotate180")
    capture.add_argument("--min-board-area-px", type=float, default=DEFAULT_MIN_BOARD_AREA_PX)
    capture.add_argument("--max-pnp-rms-px", type=float, default=DEFAULT_MAX_PNP_RMS_PX)
    capture.add_argument("--debug-images", action="store_true")
    capture.set_defaults(func=run_capture)

    solve = sub.add_parser("solve", help="Solve hand-eye calibration from a saved dataset.")
    add_common_args(solve)
    solve.add_argument("--input-dataset", default=str(DEFAULT_DATASET))
    solve.add_argument("--output-yaml", default=str(DEFAULT_RESULT))
    solve.add_argument("--method", choices=["auto", *HAND_EYE_METHODS.keys()], default="auto")
    solve.add_argument("--min-samples", type=int, default=8)
    solve.add_argument("--recommended-min-samples", type=int, default=15)
    solve.add_argument("--no-outlier-rejection", action="store_true")
    solve.add_argument("--outlier-translation-m", type=float, default=0.006)
    solve.add_argument("--outlier-rotation-deg", type=float, default=1.0)
    solve.add_argument("--outlier-rejection-rounds", type=int, default=3)
    solve.add_argument("--min-motion-rotation-deg", type=float, default=25.0)
    solve.add_argument("--min-motion-translation-m", type=float, default=0.05)
    solve.add_argument("--warn-pnp-rms-px", type=float, default=0.5)
    solve.add_argument("--max-validation-translation-m", type=float, default=DEFAULT_TARGET_TRANSLATION_ACCURACY_M)
    solve.add_argument("--max-validation-p95-translation-m", type=float, default=DEFAULT_TARGET_TRANSLATION_ACCURACY_M)
    solve.add_argument("--max-validation-rotation-deg", type=float, default=DEFAULT_TARGET_ROTATION_ACCURACY_DEG)
    solve.add_argument("--max-validation-p95-rotation-deg", type=float, default=DEFAULT_TARGET_ROTATION_ACCURACY_DEG)
    solve.add_argument("--bootstrap-iterations", type=int, default=DEFAULT_BOOTSTRAP_ITERATIONS)
    solve.add_argument("--max-bootstrap-p95-translation-m", type=float, default=DEFAULT_TARGET_TRANSLATION_ACCURACY_M)
    solve.add_argument("--max-bootstrap-p95-rotation-deg", type=float, default=DEFAULT_TARGET_ROTATION_ACCURACY_DEG)
    solve.add_argument("--leave-one-out", action="store_true")
    solve.set_defaults(func=run_solve)

    self_test = sub.add_parser("self-test", help="Run synthetic direction and solver tests.")
    self_test.set_defaults(func=run_self_test)
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    return int(args.func(args))


if __name__ == "__main__":
    raise SystemExit(main())
