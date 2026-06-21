#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
High-precision chessboard PnP camera extrinsic calibration.

Coordinate convention used by this script:
  - Transform matrices are named T_parent_child and map child coordinates into
    parent coordinates.
  - OpenCV solvePnP returns T_camera_board, because board points are transformed
    into the camera optical frame before projection.
  - If T_base_board is known, the calibrated camera pose is:
        T_base_camera = T_base_board @ inverse(T_camera_board)
  - If T_base_board is unknown, the calibrated pose is only relative to the
    chessboard frame:
        T_board_camera = inverse(T_camera_board)
  - The camera frame solved by OpenCV is the ROS optical camera frame
    (x right, y down, z forward).
"""

from __future__ import annotations

import argparse
import datetime as _dt
import glob
import math
import os
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

import cv2
import numpy as np
import yaml


SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_OUTPUT = SCRIPT_DIR / "output" / "chessboard_extrinsic_result.yaml"
DEFAULT_INTRINSICS_OUTPUT = SCRIPT_DIR / "output" / "camera_intrinsics.yaml"
DEFAULT_DEBUG_DIR = SCRIPT_DIR / "output" / "debug"
DEFAULT_INTRINSICS_DEBUG_DIR = SCRIPT_DIR / "output" / "debug_intrinsics"
FIXED_BOARD_COLS = 9
FIXED_BOARD_ROWS = 6
FIXED_SQUARE_SIZE_M = 0.025
FIXED_CORNER_ORDER = "rotate180"
FIXED_DETECTOR = "auto"
FIXED_IMAGE_TOPIC = "/down_camera/color/image_raw"
FIXED_CAMERA_INFO_TOPIC = "/down_camera/color/camera_info"
FIXED_FRAMES = 20
FIXED_SAMPLE_PERIOD_SEC = 0.25
FIXED_WAIT_SEC = 30.0
FIXED_MIN_BOARD_AREA_PX = 1000.0
FIXED_MIN_BOARD_AREA_RATIO = 0.01
FIXED_MIN_CORNER_MARGIN_PX = 0.0
FIXED_MIN_SHARPNESS_LAPLACIAN = 0.0
FIXED_MAX_PNP_RMS_PX = 1.5
FIXED_MAX_FINAL_RMS_PX = 1.5
FIXED_CAMERA_ON_BOARD_SIDE = "positive"
FIXED_MIN_SAMPLES = 1
FIXED_POSE_OUTLIER_M = 0.05
FIXED_POSE_OUTLIER_DEG = 5.0
FIXED_GLOBAL_REFINE = "auto"
FIXED_REFINE_LOSS = "soft_l1"
FIXED_LOSS_SCALE_PX = 1.0
FIXED_MAX_REFINE_ITERATIONS = 100
FIXED_REFINE_AREA_WEIGHT_MIN = 0.35
FIXED_REFINE_AREA_WEIGHT_MAX = 2.50
ROUGH_DEFAULT_BOARD_CENTER_XYZ = np.array([0.66, 0.0, 0.69], dtype=np.float64)
ROUGH_DEFAULT_BOARD_SOURCE = "rough_legacy_robot41_board_center_20260609"
FREE_BOARD_SOURCE = "free_board_reference_identity"

CAMERA_PROFILES: Dict[str, Dict[str, str]] = {
    "down_orbbec": {
        "image_topic": "/down_camera/color/image_raw",
        "camera_info_topic": "/down_camera/color/camera_info",
        "qos": "sensor_data",
        "camera_name": "down_orbbec_color",
        "description": "Current 41 robot down-looking Orbbec color camera",
    },
    "orbbec": {
        "image_topic": "/camera/color/image_raw",
        "camera_info_topic": "/camera/color/camera_info",
        "qos": "sensor_data",
        "camera_name": "orbbec_color",
        "description": "Orbbec Gemini/Astra default ROS topics",
    },
    "gemini": {
        "image_topic": "/camera/color/image_raw",
        "camera_info_topic": "/camera/color/camera_info",
        "qos": "sensor_data",
        "camera_name": "gemini_color",
        "description": "Orbbec Gemini color camera",
    },
    "astra": {
        "image_topic": "/camera/color/image_raw",
        "camera_info_topic": "/camera/color/camera_info",
        "qos": "sensor_data",
        "camera_name": "astra_color",
        "description": "Orbbec/Astra color camera",
    },
    "realsense": {
        "image_topic": "/camera/color/image_raw",
        "camera_info_topic": "/camera/color/camera_info",
        "qos": "sensor_data",
        "camera_name": "realsense_color",
        "description": "Intel RealSense color stream with standard /camera namespace",
    },
    "realsense_d435": {
        "image_topic": "/camera/color/image_raw",
        "camera_info_topic": "/camera/color/camera_info",
        "qos": "sensor_data",
        "camera_name": "realsense_d435_color",
        "description": "Intel RealSense D435/D435i common color stream",
    },
    "realsense_d455": {
        "image_topic": "/camera/color/image_raw",
        "camera_info_topic": "/camera/color/camera_info",
        "qos": "sensor_data",
        "camera_name": "realsense_d455_color",
        "description": "Intel RealSense D455 common color stream",
    },
    "zed": {
        "image_topic": "/zed/zed_node/rgb/image_rect_color",
        "camera_info_topic": "/zed/zed_node/rgb/camera_info",
        "qos": "sensor_data",
        "camera_name": "zed_rgb",
        "description": "Stereolabs ZED ROS2 wrapper rectified RGB stream",
    },
    "zed2": {
        "image_topic": "/zed2/zed_node/rgb/image_rect_color",
        "camera_info_topic": "/zed2/zed_node/rgb/camera_info",
        "qos": "sensor_data",
        "camera_name": "zed2_rgb",
        "description": "Stereolabs ZED2/ZED2i ROS2 wrapper rectified RGB stream",
    },
    "zed2i": {
        "image_topic": "/zed2i/zed_node/rgb/image_rect_color",
        "camera_info_topic": "/zed2i/zed_node/rgb/camera_info",
        "qos": "sensor_data",
        "camera_name": "zed2i_rgb",
        "description": "Stereolabs ZED2i ROS2 wrapper rectified RGB stream",
    },
    "oak": {
        "image_topic": "/oak/rgb/image_raw",
        "camera_info_topic": "/oak/rgb/camera_info",
        "qos": "sensor_data",
        "camera_name": "oak_rgb",
        "description": "Luxonis OAK/DepthAI common RGB stream",
    },
    "kinect": {
        "image_topic": "/rgb/image_raw",
        "camera_info_topic": "/rgb/camera_info",
        "qos": "sensor_data",
        "camera_name": "kinect_rgb",
        "description": "Kinect-style RGB stream; override topics if the driver namespace differs",
    },
    "azure_kinect": {
        "image_topic": "/rgb/image_raw",
        "camera_info_topic": "/rgb/camera_info",
        "qos": "sensor_data",
        "camera_name": "azure_kinect_rgb",
        "description": "Azure Kinect RGB stream; override topics for k4a driver namespaces",
    },
    "uvc": {
        "image_topic": "/image_raw",
        "camera_info_topic": "/camera_info",
        "qos": "sensor_data",
        "camera_name": "uvc_camera",
        "description": "Generic USB/UVC monocular camera",
    },
    "hp60c": {
        "image_topic": "/ascamera_hp60c/camera_publisher/rgb0/image",
        "camera_info_topic": "/ascamera_hp60c/camera_publisher/rgb0/camera_info",
        "qos": "reliable",
        "camera_name": "hp60c_rgb0",
        "description": "HP60C ascamera rgb0 stream; reliable QoS is required on current robots",
    },
    "custom": {
        "image_topic": FIXED_IMAGE_TOPIC,
        "camera_info_topic": FIXED_CAMERA_INFO_TOPIC,
        "qos": "sensor_data",
        "camera_name": "camera",
        "description": "Use explicit --image-topic/--camera-info-topic overrides",
    },
}


@dataclass
class Intrinsics:
    camera_matrix: np.ndarray
    dist_coeffs: np.ndarray
    image_width: Optional[int] = None
    image_height: Optional[int] = None
    source: str = ""


@dataclass
class Sample:
    name: str
    image_bgr: np.ndarray
    base_to_board: np.ndarray
    image_path: Optional[Path] = None


@dataclass
class PnpResult:
    sample_name: str
    accepted: bool
    reason: str
    corners_uv: Optional[np.ndarray] = None
    raw_corners_uv: Optional[np.ndarray] = None
    detector: str = ""
    board_area_px: float = 0.0
    board_area_ratio: float = 0.0
    min_corner_margin_px: float = 0.0
    sharpness_laplacian_var: float = 0.0
    quality_score: float = 0.0
    pnp_method: str = ""
    pnp_rms_px: float = float("nan")
    final_rms_px: float = float("nan")
    pose_filter_reason: str = "not_evaluated"
    board_to_camera_z_m: float = float("nan")
    base_to_board: Optional[np.ndarray] = None
    camera_to_board: Optional[np.ndarray] = None
    base_to_camera: Optional[np.ndarray] = None
    image_path: Optional[Path] = None


@dataclass
class IntrinsicsViewResult:
    sample_name: str
    accepted: bool
    reason: str
    corners_uv: Optional[np.ndarray] = None
    raw_corners_uv: Optional[np.ndarray] = None
    detector: str = ""
    board_area_px: float = 0.0
    board_area_ratio: float = 0.0
    min_corner_margin_px: float = 0.0
    sharpness_laplacian_var: float = 0.0
    quality_score: float = 0.0
    reprojection_rms_px: float = float("nan")
    rvec: Optional[np.ndarray] = None
    tvec: Optional[np.ndarray] = None
    image_path: Optional[Path] = None


def _now_iso() -> str:
    return _dt.datetime.now().astimezone().isoformat(timespec="seconds")


def _as_float_list(values: Any, expected: Optional[int] = None, label: str = "values") -> List[float]:
    if values is None:
        result: List[float] = []
    elif isinstance(values, str):
        result = [float(item) for item in values.replace(",", " ").split() if item]
    else:
        result = [float(item) for item in values]
    if expected is not None and len(result) != expected:
        raise ValueError(f"{label} must contain {expected} numeric values, got {len(result)}")
    return result


def _split_items(text: str) -> List[str]:
    return [item.strip() for item in text.replace(",", " ").split() if item.strip()]


def profile_names_text() -> str:
    return ", ".join(sorted(CAMERA_PROFILES.keys()))


def apply_camera_profile(args: argparse.Namespace) -> argparse.Namespace:
    if bool(getattr(args, "list_camera_profiles", False)):
        for name in sorted(CAMERA_PROFILES.keys()):
            profile = CAMERA_PROFILES[name]
            print(
                f"{name}: image_topic={profile['image_topic']} "
                f"camera_info_topic={profile['camera_info_topic']} "
                f"qos={profile['qos']} - {profile['description']}",
                flush=True,
            )
        raise SystemExit(0)

    profile_name = str(getattr(args, "camera_profile", "down_orbbec") or "down_orbbec").lower()
    if profile_name not in CAMERA_PROFILES:
        raise ValueError(f"Unsupported camera profile '{profile_name}'. Available: {profile_names_text()}")
    profile = CAMERA_PROFILES[profile_name]
    args.camera_profile = profile_name
    if not getattr(args, "image_topic", None):
        args.image_topic = profile["image_topic"]
    if not getattr(args, "camera_info_topic", None):
        args.camera_info_topic = profile["camera_info_topic"]
    if not getattr(args, "camera_qos", None):
        args.camera_qos = profile["qos"]
    if not getattr(args, "camera_name", None):
        args.camera_name = profile["camera_name"]
    return args


def normalize_image_to_bgr(image: np.ndarray) -> np.ndarray:
    if image is None:
        raise ValueError("image is empty")
    arr = np.asarray(image)
    if arr.ndim == 2:
        return cv2.cvtColor(arr, cv2.COLOR_GRAY2BGR)
    if arr.ndim == 3 and arr.shape[2] == 3:
        return arr.copy()
    if arr.ndim == 3 and arr.shape[2] == 4:
        return cv2.cvtColor(arr, cv2.COLOR_BGRA2BGR)
    raise ValueError(f"unsupported image shape: {arr.shape}")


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
    x, y, z, w = _as_float_list(quat, 4, "quaternion_xyzw")
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-12:
        raise ValueError("quaternion norm is zero")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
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
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = np.asarray(rotation, dtype=np.float64).reshape(3, 3)
    transform[:3, 3] = np.asarray(translation, dtype=np.float64).reshape(3)
    return transform


def invert_transform(transform: np.ndarray) -> np.ndarray:
    src = np.asarray(transform, dtype=np.float64).reshape(4, 4)
    dst = np.eye(4, dtype=np.float64)
    rot = src[:3, :3]
    trans = src[:3, 3]
    dst[:3, :3] = rot.T
    dst[:3, 3] = -rot.T @ trans
    return dst


def transform_points(transform: np.ndarray, points: np.ndarray) -> np.ndarray:
    pts = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    return (transform[:3, :3] @ pts.T).T + transform[:3, 3]


def ros_link_to_optical_transform() -> np.ndarray:
    # T_link_optical: optical x=right -> -link_y, optical y=down -> -link_z,
    # optical z=forward -> link_x.
    rotation = np.array(
        [
            [0.0, 0.0, 1.0],
            [-1.0, 0.0, 0.0],
            [0.0, -1.0, 0.0],
        ],
        dtype=np.float64,
    )
    return make_transform(rotation, [0.0, 0.0, 0.0])


def format_vec(values: Sequence[float], precision: int = 6) -> str:
    return "[" + ", ".join(f"{float(v):.{precision}f}" for v in values) + "]"


def format_urdf_origin(transform: np.ndarray) -> str:
    xyz = transform[:3, 3]
    rpy = matrix_to_rpy(transform[:3, :3])
    xyz_text = " ".join(f"{float(value):.9f}" for value in xyz)
    rpy_text = " ".join(f"{float(value):.9f}" for value in rpy)
    return f'<origin xyz="{xyz_text}" rpy="{rpy_text}"/>'


def transform_to_yaml_node(transform: np.ndarray) -> Dict[str, Any]:
    rpy = matrix_to_rpy(transform[:3, :3])
    quat = matrix_to_quat_xyzw(transform[:3, :3])
    return {
        "xyz_m": [float(v) for v in transform[:3, 3]],
        "rpy_rad": [float(v) for v in rpy],
        "quaternion_xyzw": [float(v) for v in quat],
        "matrix_4x4": [[float(v) for v in row] for row in transform],
        "urdf_origin": format_urdf_origin(transform),
    }


def transform_with_source_to_yaml_node(transform: np.ndarray, source: str) -> Dict[str, Any]:
    node = transform_to_yaml_node(transform)
    node["source"] = source
    return node


def parse_pose_node(node: Any, label: str) -> np.ndarray:
    if node is None:
        raise ValueError(f"{label} is required")
    if isinstance(node, (list, tuple, np.ndarray)):
        values = _as_float_list(node, None, label)
        if len(values) == 16:
            return np.asarray(values, dtype=np.float64).reshape(4, 4)
        if len(values) == 7:
            return make_transform(quat_xyzw_to_matrix(values[3:7]), values[0:3])
        if len(values) == 6:
            return make_transform(rpy_to_matrix(values[3], values[4], values[5]), values[0:3])
        raise ValueError(f"{label} list must contain 6, 7, or 16 values")
    if not isinstance(node, dict):
        raise ValueError(f"{label} must be a mapping or numeric list")

    matrix = node.get("matrix_4x4", node.get("matrix", None))
    if matrix is not None:
        arr = np.asarray(matrix, dtype=np.float64)
        if arr.size != 16:
            raise ValueError(f"{label}.matrix_4x4 must contain 16 values")
        return arr.reshape(4, 4)

    xyz = node.get("xyz_m", node.get("xyz", node.get("translation", None)))
    if xyz is None:
        raise ValueError(f"{label} must contain xyz_m/xyz/translation or matrix_4x4")
    xyz_values = _as_float_list(xyz, 3, f"{label}.xyz_m")

    quat = node.get("quaternion_xyzw", node.get("quat_xyzw", None))
    if quat is not None:
        return make_transform(quat_xyzw_to_matrix(quat), xyz_values)

    rpy = node.get("rpy_rad", node.get("rpy", None))
    if rpy is None:
        rpy = [0.0, 0.0, 0.0]
    rpy_values = _as_float_list(rpy, 3, f"{label}.rpy_rad")
    return make_transform(rpy_to_matrix(rpy_values[0], rpy_values[1], rpy_values[2]), xyz_values)


def has_nonzero_values(values: Optional[Sequence[float]], tol: float = 1e-12) -> bool:
    if values is None:
        return False
    return any(abs(float(value)) > tol for value in values)


def estimate_transform_from_correspondences(source_points: np.ndarray, target_points: np.ndarray) -> Tuple[np.ndarray, Dict[str, Any]]:
    source = np.asarray(source_points, dtype=np.float64).reshape(-1, 3)
    target = np.asarray(target_points, dtype=np.float64).reshape(-1, 3)
    if source.shape != target.shape:
        raise ValueError("source and target point arrays must have the same shape")
    if source.shape[0] < 3:
        raise ValueError("at least 3 measured board corners are required")

    source_center = np.mean(source, axis=0)
    target_center = np.mean(target, axis=0)
    source_centered = source - source_center.reshape(1, 3)
    target_centered = target - target_center.reshape(1, 3)
    if np.linalg.matrix_rank(source_centered) < 2:
        raise ValueError("measured board corner indices must not be collinear")

    covariance = source_centered.T @ target_centered
    u, _singular_values, vt = np.linalg.svd(covariance)
    rotation = vt.T @ u.T
    if float(np.linalg.det(rotation)) < 0.0:
        vt[-1, :] *= -1.0
        rotation = vt.T @ u.T
    translation = target_center - rotation @ source_center
    transform = make_transform(rotation, translation)

    fitted = transform_points(transform, source)
    residuals = np.linalg.norm(fitted - target, axis=1)
    stats = {
        "count": int(source.shape[0]),
        "rms_m": float(np.sqrt(np.mean(residuals * residuals))),
        "max_m": float(np.max(residuals)),
        "median_m": float(np.median(residuals)),
        "residuals_m": [float(value) for value in residuals],
        "measured_points_base": [[float(v) for v in row] for row in target],
        "board_points": [[float(v) for v in row] for row in source],
    }
    return transform, stats


def load_base_board_corners_yaml(path_text: str) -> List[Tuple[int, np.ndarray]]:
    path = Path(path_text).expanduser().resolve()
    with path.open("r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    root = data.get("base_board_corners", data.get("board_corners", data))
    if not isinstance(root, list):
        raise ValueError("--base-board-corners-yaml must contain a base_board_corners list")
    corners: List[Tuple[int, np.ndarray]] = []
    for item in root:
        if not isinstance(item, dict):
            raise ValueError("each base_board_corners item must be a mapping")
        if "index" not in item or "xyz_m" not in item:
            raise ValueError("each base_board_corners item must contain index and xyz_m")
        index = int(item["index"])
        xyz = np.asarray(_as_float_list(item["xyz_m"], 3, f"base_board_corners[{index}].xyz_m"), dtype=np.float64)
        corners.append((index, xyz))
    return corners


def base_board_corners_from_args(args: argparse.Namespace, board_points: np.ndarray) -> List[Tuple[int, np.ndarray]]:
    corners: List[Tuple[int, np.ndarray]] = []
    if getattr(args, "base_board_corners_yaml", ""):
        corners.extend(load_base_board_corners_yaml(args.base_board_corners_yaml))
    for values in list(getattr(args, "base_board_corner", []) or []):
        parsed = _as_float_list(values, 4, "--base-board-corner")
        corners.append((int(parsed[0]), np.asarray(parsed[1:4], dtype=np.float64)))

    seen = set()
    for index, _xyz in corners:
        if index in seen:
            raise ValueError(f"duplicate --base-board-corner index: {index}")
        if index < 0 or index >= int(board_points.shape[0]):
            raise ValueError(f"--base-board-corner index {index} is outside 0..{int(board_points.shape[0]) - 1}")
        seen.add(index)
    return corners


def resolve_reference_to_board(args: argparse.Namespace, board_points: np.ndarray) -> Tuple[np.ndarray, str, str]:
    manual_xyz_supplied = args.base_to_board_xyz is not None
    manual_rpy_nonzero = has_nonzero_values(args.base_to_board_rpy)
    measured_corners = base_board_corners_from_args(args, board_points)
    if bool(args.use_default_base_board_pose) and manual_xyz_supplied:
        raise ValueError("--use-default-base-board-pose cannot be combined with --base-to-board-xyz")
    if bool(args.use_default_base_board_pose) and manual_rpy_nonzero:
        raise ValueError("--use-default-base-board-pose cannot be combined with --base-to-board-rpy")
    if bool(args.use_default_base_board_pose) and measured_corners:
        raise ValueError("--use-default-base-board-pose cannot be combined with measured base board corners")
    if manual_xyz_supplied and measured_corners:
        raise ValueError("--base-to-board-xyz cannot be combined with measured base board corners")
    if manual_rpy_nonzero and not manual_xyz_supplied:
        raise ValueError("--base-to-board-rpy requires --base-to-board-xyz")

    if bool(args.use_default_base_board_pose):
        if not bool(getattr(args, "allow_rough_default_base_board_pose", False)):
            raise ValueError(
                "--use-default-base-board-pose is a rough legacy shortcut and is disabled for formal calibration. "
                "Measure --base-to-board-xyz/--base-to-board-rpy or pass at least 3 --base-board-corner entries. "
                "Use --allow-rough-default-base-board-pose only for diagnostics."
            )
        args.reference_to_board_measurement = {
            "method": "rough_legacy_default",
            "warning": "rough default board pose; not accepted for formal calibration",
        }
        return make_transform(np.eye(3, dtype=np.float64), ROUGH_DEFAULT_BOARD_CENTER_XYZ), ROUGH_DEFAULT_BOARD_SOURCE, "base_link"

    if measured_corners:
        source = np.asarray([board_points[index] for index, _xyz in measured_corners], dtype=np.float64)
        target = np.asarray([xyz for _index, xyz in measured_corners], dtype=np.float64)
        transform, stats = estimate_transform_from_correspondences(source, target)
        stats["method"] = "measured_base_board_inner_corners"
        stats["corner_indices"] = [int(index) for index, _xyz in measured_corners]
        args.reference_to_board_measurement = stats
        return transform, "measured_base_board_inner_corners", "base_link"

    if manual_xyz_supplied:
        xyz = _as_float_list(args.base_to_board_xyz, 3, "--base-to-board-xyz")
        rpy = _as_float_list(args.base_to_board_rpy, 3, "--base-to-board-rpy")
        args.reference_to_board_measurement = {
            "method": "manual_xyz_rpy",
            "warning": "manual board center/rpy; accuracy is limited by physical measurement",
        }
        return make_transform(rpy_to_matrix(rpy[0], rpy[1], rpy[2]), xyz), "manual_base_to_board_pose", "base_link"

    args.reference_to_board_measurement = {"method": "free_board_identity"}
    return np.eye(4, dtype=np.float64), FREE_BOARD_SOURCE, "chessboard"


def _node_data(node: Any) -> Any:
    if isinstance(node, dict) and "data" in node:
        return node["data"]
    return node


def load_intrinsics_yaml(path: str) -> Intrinsics:
    yaml_path = Path(os.path.expanduser(path)).resolve()
    with yaml_path.open("r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}

    matrix_data = None
    dist_data: Any = []
    width = data.get("image_width", data.get("width", None))
    height = data.get("image_height", data.get("height", None))

    if "camera_matrix" in data:
        matrix_data = _node_data(data["camera_matrix"])
        dist_data = _node_data(data.get("distortion_coefficients", []))
    elif "K" in data:
        matrix_data = data["K"]
        dist_data = data.get("D", [])
    elif all(key in data for key in ("fx", "fy", "cx", "cy")):
        fx, fy, cx, cy = float(data["fx"]), float(data["fy"]), float(data["cx"]), float(data["cy"])
        camera_matrix = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)
        dist_coeffs = np.asarray(data.get("dist", data.get("D", [])), dtype=np.float64).reshape(-1)
        return Intrinsics(camera_matrix, dist_coeffs, width, height, str(yaml_path))

    if matrix_data is None:
        raise ValueError(f"Unsupported intrinsics YAML format: {yaml_path}")

    camera_matrix = np.asarray(matrix_data, dtype=np.float64).reshape(3, 3)
    dist_coeffs = np.asarray(dist_data, dtype=np.float64).reshape(-1)
    if dist_coeffs.size == 0:
        dist_coeffs = np.zeros((5,), dtype=np.float64)
    return Intrinsics(
        camera_matrix=camera_matrix,
        dist_coeffs=dist_coeffs,
        image_width=int(width) if width is not None else None,
        image_height=int(height) if height is not None else None,
        source=str(yaml_path),
    )


def intrinsics_from_args(args: argparse.Namespace) -> Optional[Intrinsics]:
    if args.intrinsics_yaml:
        return load_intrinsics_yaml(args.intrinsics_yaml)
    if args.fx is None or args.fy is None or args.cx is None or args.cy is None:
        return None
    camera_matrix = np.array(
        [[float(args.fx), 0.0, float(args.cx)], [0.0, float(args.fy), float(args.cy)], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    dist_coeffs = np.asarray(_as_float_list(args.dist or [], None, "--dist"), dtype=np.float64).reshape(-1)
    if dist_coeffs.size == 0:
        dist_coeffs = np.zeros((5,), dtype=np.float64)
    return Intrinsics(camera_matrix, dist_coeffs, source="command_line")


def build_board_points(cols: int, rows: int, square_size_m: float) -> np.ndarray:
    if cols < 2 or rows < 2:
        raise ValueError("chessboard must have at least 2x2 inner corners")
    # Fixed board definition:
    # - board origin is the chessboard center
    # - corner 0 has positive board x/y
    # - x decreases by row index and y decreases by column index
    points = np.zeros((cols * rows, 3), dtype=np.float64)
    x_values = ((float(rows) - 1.0) * 0.5 - np.arange(rows, dtype=np.float64)) * float(square_size_m)
    y_values = ((float(cols) - 1.0) * 0.5 - np.arange(cols, dtype=np.float64)) * float(square_size_m)
    index = 0
    for row_idx in range(rows):
        for col_idx in range(cols):
            points[index, 0] = x_values[row_idx]
            points[index, 1] = y_values[col_idx]
            index += 1
    return points


def reorder_corners(corners_uv: np.ndarray, cols: int, rows: int, order: str) -> np.ndarray:
    grid = np.asarray(corners_uv, dtype=np.float64).reshape(rows, cols, 2)
    if order == "opencv":
        ordered = grid
    elif order == "rotate180":
        ordered = grid[::-1, ::-1]
    elif order in ("flip_x", "flip_cols"):
        ordered = grid[:, ::-1]
    elif order in ("flip_y", "flip_rows"):
        ordered = grid[::-1, :]
    else:
        raise ValueError(f"Unsupported corner order: {order}")
    return ordered.reshape(rows * cols, 2)


def detect_chessboard(
    image_bgr: np.ndarray,
    cols: int,
    rows: int,
    detector: str,
    corner_order: str,
) -> Tuple[Optional[np.ndarray], Optional[np.ndarray], str, float]:
    gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY)
    pattern_size = (int(cols), int(rows))
    methods: List[str]
    if detector == "auto":
        methods = ["sb", "legacy"]
    else:
        methods = [detector]

    for scale in (1.0, 2.0, 4.0):
        if scale == 1.0:
            gray_scaled = gray
        else:
            gray_scaled = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)

        for method in methods:
            if method == "sb":
                if not hasattr(cv2, "findChessboardCornersSB"):
                    continue
                flags = 0
                for name in ("CALIB_CB_NORMALIZE_IMAGE", "CALIB_CB_EXHAUSTIVE", "CALIB_CB_ACCURACY"):
                    if hasattr(cv2, name):
                        flags |= int(getattr(cv2, name))
                ok, corners = cv2.findChessboardCornersSB(gray_scaled, pattern_size, flags=flags)
                if ok and corners is not None and len(corners) == cols * rows:
                    raw = corners.reshape(-1, 2).astype(np.float64) / float(scale)
                    ordered = reorder_corners(raw, cols, rows, corner_order)
                    area = float(cv2.contourArea(cv2.convexHull(ordered.astype(np.float32))))
                    detector_label = "findChessboardCornersSB" if scale == 1.0 else f"findChessboardCornersSB@{scale:.0f}x"
                    return ordered, raw, detector_label, area

            if method == "legacy":
                flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
                if hasattr(cv2, "CALIB_CB_FILTER_QUADS"):
                    flags |= int(cv2.CALIB_CB_FILTER_QUADS)
                ok, corners = cv2.findChessboardCorners(gray_scaled, pattern_size, flags=flags)
                if ok and corners is not None and len(corners) == cols * rows:
                    criteria = (
                        cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,
                        80,
                        1e-4,
                    )
                    refined = cv2.cornerSubPix(gray_scaled, corners, (11, 11), (-1, -1), criteria)
                    raw = refined.reshape(-1, 2).astype(np.float64) / float(scale)
                    ordered = reorder_corners(raw, cols, rows, corner_order)
                    area = float(cv2.contourArea(cv2.convexHull(ordered.astype(np.float32))))
                    detector_label = (
                        "findChessboardCorners+cornerSubPix"
                        if scale == 1.0
                        else f"findChessboardCorners+cornerSubPix@{scale:.0f}x"
                    )
                    return ordered, raw, detector_label, area

    return None, None, "", 0.0


def chessboard_quality_metrics(
    image_bgr: np.ndarray,
    corners_uv: Optional[np.ndarray],
    board_area_px: Optional[float] = None,
) -> Dict[str, float]:
    height, width = image_bgr.shape[:2]
    if corners_uv is None:
        return {
            "board_area_px2": 0.0,
            "board_area_ratio": 0.0,
            "min_corner_margin_px": 0.0,
            "sharpness_laplacian_var": 0.0,
            "quality_score": 0.0,
        }

    corners = np.asarray(corners_uv, dtype=np.float64).reshape(-1, 2)
    area = float(board_area_px) if board_area_px is not None else float(cv2.contourArea(cv2.convexHull(corners.astype(np.float32))))
    image_area = max(float(width * height), 1.0)
    x_values = corners[:, 0]
    y_values = corners[:, 1]
    min_margin = float(
        min(
            np.min(x_values),
            np.min(y_values),
            max(float(width - 1), 0.0) - np.max(x_values),
            max(float(height - 1), 0.0) - np.max(y_values),
        )
    )

    x0 = max(0, int(math.floor(float(np.min(x_values)))) - 8)
    y0 = max(0, int(math.floor(float(np.min(y_values)))) - 8)
    x1 = min(width, int(math.ceil(float(np.max(x_values)))) + 9)
    y1 = min(height, int(math.ceil(float(np.max(y_values)))) + 9)
    patch = image_bgr[y0:y1, x0:x1]
    if patch.size:
        gray_patch = cv2.cvtColor(patch, cv2.COLOR_BGR2GRAY)
        sharpness = float(cv2.Laplacian(gray_patch, cv2.CV_64F).var())
    else:
        sharpness = 0.0

    area_ratio = float(area / image_area)
    margin_score = max(min_margin, 0.0) / max(float(min(width, height)), 1.0)
    sharpness_score = min(max(sharpness, 0.0), 1000.0) / 1000.0
    quality_score = float(area_ratio * (1.0 + margin_score) * (1.0 + sharpness_score))
    return {
        "board_area_px2": area,
        "board_area_ratio": area_ratio,
        "min_corner_margin_px": min_margin,
        "sharpness_laplacian_var": sharpness,
        "quality_score": quality_score,
    }


def assign_chessboard_quality(target: Any, image_bgr: np.ndarray, corners_uv: Optional[np.ndarray], area: float) -> None:
    metrics = chessboard_quality_metrics(image_bgr, corners_uv, area)
    target.board_area_px = float(metrics["board_area_px2"])
    target.board_area_ratio = float(metrics["board_area_ratio"])
    target.min_corner_margin_px = float(metrics["min_corner_margin_px"])
    target.sharpness_laplacian_var = float(metrics["sharpness_laplacian_var"])
    target.quality_score = float(metrics["quality_score"])


def quality_rejection_reason(target: Any, args: argparse.Namespace) -> Optional[str]:
    min_area_ratio = float(getattr(args, "min_board_area_ratio", 0.0) or 0.0)
    min_margin = float(getattr(args, "min_corner_margin_px", 0.0) or 0.0)
    min_sharpness = float(getattr(args, "min_sharpness_laplacian", 0.0) or 0.0)
    if min_area_ratio > 0.0 and float(target.board_area_ratio) < min_area_ratio:
        return f"board_area_ratio_too_small:{target.board_area_ratio:.6f}<threshold:{min_area_ratio:.6f}"
    if min_margin > 0.0 and float(target.min_corner_margin_px) < min_margin:
        return f"corner_margin_too_small:{target.min_corner_margin_px:.2f}px<threshold:{min_margin:.2f}px"
    if min_sharpness > 0.0 and float(target.sharpness_laplacian_var) < min_sharpness:
        return f"image_too_blurry:{target.sharpness_laplacian_var:.3f}<threshold:{min_sharpness:.3f}"
    return None


def expand_image_inputs(image_args: Sequence[str]) -> List[Path]:
    paths: List[Path] = []
    for item in image_args:
        expanded = os.path.expanduser(item)
        matches = sorted(glob.glob(expanded))
        if matches:
            paths.extend(Path(match).resolve() for match in matches)
            continue
        path = Path(expanded).resolve()
        if path.is_dir():
            for pattern in ("*.png", "*.jpg", "*.jpeg", "*.bmp", "*.tif", "*.tiff"):
                paths.extend(sorted(path.glob(pattern)))
        else:
            paths.append(path)
    unique: List[Path] = []
    seen = set()
    for path in paths:
        key = str(path)
        if key in seen:
            continue
        seen.add(key)
        unique.append(path)
    return unique


def load_image_samples(args: argparse.Namespace, base_to_board: np.ndarray) -> List[Sample]:
    image_inputs = list(getattr(args, "images", []) or [])
    if not image_inputs:
        return []
    image_paths = expand_image_inputs(image_inputs)
    samples: List[Sample] = []
    for image_path in image_paths:
        if not image_path.exists():
            raise FileNotFoundError(f"image not found: {image_path}")
        image = cv2.imread(str(image_path), cv2.IMREAD_UNCHANGED)
        if image is None:
            raise RuntimeError(f"failed to read image: {image_path}")
        samples.append(
            Sample(
                name=image_path.stem,
                image_bgr=normalize_image_to_bgr(image),
                base_to_board=base_to_board,
                image_path=image_path,
            )
        )
    if not samples:
        raise RuntimeError("No images matched --images input")
    return samples


def get_ros_qos_profile(qos_name: str) -> Any:
    try:
        from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
        from rclpy.qos import qos_profile_sensor_data
    except Exception as exc:
        raise RuntimeError("ROS QoS setup requires rclpy") from exc

    normalized = str(qos_name or "sensor_data").lower().replace("-", "_")
    if normalized in ("sensor_data", "best_effort", "besteffort"):
        return qos_profile_sensor_data
    if normalized == "reliable":
        return QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
    if normalized == "system_default":
        return 10
    raise ValueError("--camera-qos must be sensor_data, reliable, or system_default")


def project_camera_points(points_camera: np.ndarray, intrinsics: Intrinsics) -> np.ndarray:
    projected, _ = cv2.projectPoints(
        np.asarray(points_camera, dtype=np.float64).reshape(-1, 3),
        np.zeros((3, 1), dtype=np.float64),
        np.zeros((3, 1), dtype=np.float64),
        intrinsics.camera_matrix.astype(np.float64),
        intrinsics.dist_coeffs.astype(np.float64),
    )
    return projected.reshape(-1, 2)


def pnp_rms_px(
    object_points: np.ndarray,
    image_points: np.ndarray,
    rvec: np.ndarray,
    tvec: np.ndarray,
    intrinsics: Intrinsics,
) -> float:
    projected, _ = cv2.projectPoints(
        object_points.astype(np.float64),
        np.asarray(rvec, dtype=np.float64).reshape(3, 1),
        np.asarray(tvec, dtype=np.float64).reshape(3, 1),
        intrinsics.camera_matrix.astype(np.float64),
        intrinsics.dist_coeffs.astype(np.float64),
    )
    delta = projected.reshape(-1, 2) - image_points.reshape(-1, 2)
    return float(np.sqrt(np.mean(np.sum(delta * delta, axis=1))))


def board_to_camera_z_m(camera_to_board: np.ndarray) -> float:
    return float(invert_transform(camera_to_board)[2, 3])


def board_side_matches(board_camera_z: float, preferred_side: str, tol: float = 1e-6) -> bool:
    if preferred_side == "any":
        return True
    if preferred_side == "positive":
        return bool(board_camera_z > tol)
    if preferred_side == "negative":
        return bool(board_camera_z < -tol)
    raise ValueError(f"Unsupported board side preference: {preferred_side}")


def board_side_label(board_camera_z: float, tol: float = 1e-6) -> str:
    if board_camera_z > tol:
        return "positive"
    if board_camera_z < -tol:
        return "negative"
    return "plane"


def solve_board_pose_pnp(
    object_points: np.ndarray,
    image_points: np.ndarray,
    intrinsics: Intrinsics,
    preferred_board_side: str,
) -> Tuple[np.ndarray, float, str]:
    obj = np.asarray(object_points, dtype=np.float64).reshape(-1, 3)
    uv = np.asarray(image_points, dtype=np.float64).reshape(-1, 2)
    raw_candidates: List[Tuple[np.ndarray, np.ndarray, int, str]] = []

    if hasattr(cv2, "solvePnPGeneric") and hasattr(cv2, "SOLVEPNP_IPPE"):
        try:
            result = cv2.solvePnPGeneric(
                obj,
                uv,
                intrinsics.camera_matrix.astype(np.float64),
                intrinsics.dist_coeffs.astype(np.float64),
                flags=cv2.SOLVEPNP_IPPE,
            )
            ok = bool(result[0])
            rvecs = result[1] if len(result) > 1 else []
            tvecs = result[2] if len(result) > 2 else []
            if ok:
                for rvec, tvec in zip(rvecs, tvecs):
                    if not np.all(np.isfinite(rvec)) or not np.all(np.isfinite(tvec)):
                        continue
                    raw_candidates.append((np.asarray(rvec), np.asarray(tvec), 0, "IPPE"))
        except cv2.error:
            pass

    try:
        ok, rvec, tvec = cv2.solvePnP(
            obj,
            uv,
            intrinsics.camera_matrix.astype(np.float64),
            intrinsics.dist_coeffs.astype(np.float64),
            flags=cv2.SOLVEPNP_ITERATIVE,
        )
        if ok and np.all(np.isfinite(rvec)) and np.all(np.isfinite(tvec)):
            raw_candidates.append((np.asarray(rvec), np.asarray(tvec), 1, "ITERATIVE"))
    except cv2.error:
        pass

    if not raw_candidates:
        raise RuntimeError("cv2.solvePnP failed")

    # (rms, positive_depth, board_side_ok, method_priority, rzz_sort, rvec, tvec, method, board_side_z)
    candidates: List[Tuple[float, bool, bool, int, float, np.ndarray, np.ndarray, str, float]] = []

    def append_candidate(rvec_value: np.ndarray, tvec_value: np.ndarray, method_priority: int, method_name: str) -> None:
        if not np.all(np.isfinite(rvec_value)) or not np.all(np.isfinite(tvec_value)):
            return
        rms = pnp_rms_px(obj, uv, rvec_value, tvec_value, intrinsics)
        if not math.isfinite(rms):
            return
        rot, _ = cv2.Rodrigues(np.asarray(rvec_value, dtype=np.float64).reshape(3, 1))
        camera_to_board = make_transform(rot, np.asarray(tvec_value, dtype=np.float64).reshape(3))
        cam_pts = transform_points(camera_to_board, obj)
        positive_depth = bool(np.all(cam_pts[:, 2] > 1e-5))
        board_side_z = board_to_camera_z_m(camera_to_board)
        rzz_sort = 0.0 if method_name.startswith("ITERATIVE") else (1.0 if float(rot[2, 2]) > 0.0 else -1.0)
        candidates.append(
            (
                rms,
                positive_depth,
                board_side_matches(board_side_z, preferred_board_side),
                method_priority,
                rzz_sort,
                np.asarray(rvec_value, dtype=np.float64),
                np.asarray(tvec_value, dtype=np.float64),
                method_name,
                board_side_z,
            )
        )

    for raw_rvec, raw_tvec, method_priority, method_name in raw_candidates:
        append_candidate(raw_rvec, raw_tvec, method_priority, method_name)
        if hasattr(cv2, "solvePnPRefineLM"):
            try:
                criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 80, 1e-9)
                refined = cv2.solvePnPRefineLM(
                    obj,
                    uv,
                    intrinsics.camera_matrix.astype(np.float64),
                    intrinsics.dist_coeffs.astype(np.float64),
                    np.asarray(raw_rvec, dtype=np.float64).reshape(3, 1).copy(),
                    np.asarray(raw_tvec, dtype=np.float64).reshape(3, 1).copy(),
                    criteria,
                )
                if isinstance(refined, tuple) and len(refined) >= 2:
                    append_candidate(refined[0], refined[1], method_priority, f"{method_name}+LM")
            except cv2.error:
                pass
        else:
            try:
                ok, refined_rvec, refined_tvec = cv2.solvePnP(
                    obj,
                    uv,
                    intrinsics.camera_matrix.astype(np.float64),
                    intrinsics.dist_coeffs.astype(np.float64),
                    np.asarray(raw_rvec, dtype=np.float64).reshape(3, 1).copy(),
                    np.asarray(raw_tvec, dtype=np.float64).reshape(3, 1).copy(),
                    True,
                    flags=cv2.SOLVEPNP_ITERATIVE,
                )
                if ok:
                    append_candidate(refined_rvec, refined_tvec, method_priority, f"{method_name}+ITERATIVE")
            except cv2.error:
                pass

    if not candidates:
        raise RuntimeError("cv2.solvePnP produced no finite candidates")

    candidates.sort(key=lambda item: (not item[1], not item[2], item[3], item[4], item[0]))
    _rms0, positive, board_side_ok, _method_priority, _Rzz, rvec, tvec, method, board_side_z = candidates[0]
    if not positive:
        raise RuntimeError("PnP selected pose has non-positive board depth; check corner order or board pose")
    if preferred_board_side != "any" and not board_side_ok:
        raise RuntimeError(
            "PnP selected pose places the camera on the wrong chessboard side: "
            f"expected {preferred_board_side}, got {board_side_label(board_side_z)} "
            f"(board_to_camera_z={board_side_z:.6f} m). Check board pose/orientation and corner order."
        )

    rvec = np.asarray(rvec, dtype=np.float64).reshape(3, 1).copy()
    tvec = np.asarray(tvec, dtype=np.float64).reshape(3, 1).copy()

    rms = pnp_rms_px(obj, uv, rvec, tvec, intrinsics)
    rotation, _ = cv2.Rodrigues(rvec)
    camera_to_board = make_transform(rotation, tvec.reshape(3))
    cam_pts = transform_points(camera_to_board, obj)
    if not bool(np.all(cam_pts[:, 2] > 1e-5)):
        raise RuntimeError("Refined PnP pose has non-positive board depth; check corner order")
    final_board_side_z = board_to_camera_z_m(camera_to_board)
    if preferred_board_side != "any" and not board_side_matches(final_board_side_z, preferred_board_side):
        raise RuntimeError(
            "Selected PnP pose crossed to the wrong chessboard side after candidate scoring: "
            f"expected {preferred_board_side}, got {board_side_label(final_board_side_z)} "
            f"(board_to_camera_z={final_board_side_z:.6f} m)."
        )
    return camera_to_board, rms, method


def process_sample(
    sample: Sample,
    board_points: np.ndarray,
    intrinsics: Intrinsics,
    args: argparse.Namespace,
) -> PnpResult:
    result = PnpResult(
        sample_name=sample.name,
        accepted=False,
        reason="not_processed",
        base_to_board=sample.base_to_board,
        image_path=sample.image_path,
    )
    corners, raw, detector_name, area = detect_chessboard(
        sample.image_bgr,
        args.cols,
        args.rows,
        args.detector,
        args.corner_order,
    )
    result.raw_corners_uv = raw
    result.corners_uv = corners
    result.detector = detector_name
    assign_chessboard_quality(result, sample.image_bgr, corners, area)

    if corners is None:
        result.reason = "chessboard_not_found"
        return result
    if result.board_area_px < float(args.min_board_area_px):
        result.reason = f"board_area_too_small:{result.board_area_px:.1f}px2<threshold:{float(args.min_board_area_px):.1f}px2"
        return result
    quality_reason = quality_rejection_reason(result, args)
    if quality_reason is not None:
        result.reason = quality_reason
        return result

    try:
        camera_to_board, rms, method = solve_board_pose_pnp(
            board_points,
            corners,
            intrinsics,
            args.camera_on_board_side,
        )
    except Exception as exc:
        result.reason = f"pnp_failed:{type(exc).__name__}:{exc}"
        return result

    base_to_camera = sample.base_to_board @ invert_transform(camera_to_board)
    result.camera_to_board = camera_to_board
    result.base_to_camera = base_to_camera
    result.pnp_rms_px = rms
    result.pnp_method = method
    result.board_to_camera_z_m = board_to_camera_z_m(camera_to_board)
    if rms > float(args.max_pnp_rms_px):
        result.reason = f"pnp_rms_too_high:{rms:.3f}px"
        return result

    result.accepted = True
    result.reason = "ok"
    return result


def project_board_from_base_pose(
    board_points: np.ndarray,
    base_to_board: np.ndarray,
    base_to_camera: np.ndarray,
    intrinsics: Intrinsics,
) -> np.ndarray:
    base_points = transform_points(base_to_board, board_points)
    camera_points = transform_points(invert_transform(base_to_camera), base_points)
    return project_camera_points(camera_points, intrinsics)


def final_rms_for_result(
    result: PnpResult,
    board_points: np.ndarray,
    base_to_camera: np.ndarray,
    intrinsics: Intrinsics,
) -> float:
    if result.corners_uv is None or result.base_to_board is None:
        return float("nan")
    projected = project_board_from_base_pose(board_points, result.base_to_board, base_to_camera, intrinsics)
    delta = projected - result.corners_uv
    return float(np.sqrt(np.mean(np.sum(delta * delta, axis=1))))


def reprojection_error_stats(
    result: PnpResult,
    board_points: np.ndarray,
    base_to_camera: np.ndarray,
    intrinsics: Intrinsics,
) -> Dict[str, Any]:
    if result.corners_uv is None or result.base_to_board is None:
        return {"count": 0, "rms_px": None, "median_px": None, "p95_px": None, "max_px": None}
    projected = project_board_from_base_pose(board_points, result.base_to_board, base_to_camera, intrinsics)
    distances = np.linalg.norm(projected - result.corners_uv.reshape(-1, 2), axis=1)
    return {
        "count": int(distances.size),
        "rms_px": float(np.sqrt(np.mean(distances * distances))),
        "median_px": float(np.median(distances)),
        "p95_px": float(np.percentile(distances, 95.0)),
        "max_px": float(np.max(distances)),
    }


def numeric_stats(values: Sequence[float]) -> Dict[str, Any]:
    finite = [float(value) for value in values if math.isfinite(float(value))]
    if not finite:
        return {"count": 0, "min": None, "median": None, "p95": None, "max": None, "mean": None}
    arr = np.asarray(finite, dtype=np.float64)
    return {
        "count": int(arr.size),
        "min": float(np.min(arr)),
        "median": float(np.median(arr)),
        "p95": float(np.percentile(arr, 95.0)),
        "max": float(np.max(arr)),
        "mean": float(np.mean(arr)),
    }


def rotation_angle_deg(a: np.ndarray, b: np.ndarray) -> float:
    delta = np.asarray(a, dtype=np.float64).reshape(3, 3).T @ np.asarray(b, dtype=np.float64).reshape(3, 3)
    cos_value = max(-1.0, min(1.0, (float(np.trace(delta)) - 1.0) * 0.5))
    return math.degrees(math.acos(cos_value))


def weighted_quaternion_average(rotations: Sequence[np.ndarray], weights: np.ndarray) -> np.ndarray:
    quats = [matrix_to_quat_xyzw(rot) for rot in rotations]
    ref = quats[0]
    aligned = []
    for quat in quats:
        aligned.append(-quat if float(np.dot(ref, quat)) < 0.0 else quat)
    a = np.zeros((4, 4), dtype=np.float64)
    for quat, weight in zip(aligned, weights):
        a += float(weight) * np.outer(quat, quat)
    eigen_values, eigen_vectors = np.linalg.eigh(a)
    quat = eigen_vectors[:, int(np.argmax(eigen_values))]
    if quat[3] < 0.0:
        quat = -quat
    return quat_xyzw_to_matrix(quat)


def robust_pose_average(results: Sequence[PnpResult], args: argparse.Namespace) -> Tuple[np.ndarray, List[PnpResult]]:
    valid = [item for item in results if item.accepted and item.base_to_camera is not None]
    if not valid:
        raise RuntimeError("No accepted samples available for pose averaging")

    translations = np.asarray([item.base_to_camera[:3, 3] for item in valid], dtype=np.float64)
    median_t = np.median(translations, axis=0)
    dist = np.linalg.norm(translations - median_t.reshape(1, 3), axis=1)
    inliers = [item for item, distance in zip(valid, dist) if distance <= float(args.pose_outlier_m)]

    if not inliers:
        inliers = valid

    rotations_initial = [item.base_to_camera[:3, :3] for item in inliers]
    weights_initial = np.ones((len(inliers),), dtype=np.float64)
    mean_rotation = weighted_quaternion_average(rotations_initial, weights_initial)
    filtered = [
        item
        for item in inliers
        if rotation_angle_deg(mean_rotation, item.base_to_camera[:3, :3]) <= float(args.pose_outlier_deg)
    ]
    if filtered:
        inliers = filtered

    weights = np.asarray(
        [
            (1.0 / max(float(item.pnp_rms_px) ** 2, 1e-6))
            * max(float(item.quality_score), float(item.board_area_ratio), 1e-6)
            for item in inliers
        ],
        dtype=np.float64,
    )
    if float(np.sum(weights)) <= 0.0:
        weights = np.ones((len(inliers),), dtype=np.float64)
    weights /= float(np.sum(weights))
    translation = np.sum(
        np.asarray([item.base_to_camera[:3, 3] for item in inliers], dtype=np.float64) * weights.reshape(-1, 1),
        axis=0,
    )
    rotation = weighted_quaternion_average([item.base_to_camera[:3, :3] for item in inliers], weights)
    return make_transform(rotation, translation), inliers


def global_refine_pose(
    initial_base_to_camera: np.ndarray,
    results: Sequence[PnpResult],
    board_points: np.ndarray,
    intrinsics: Intrinsics,
    args: argparse.Namespace,
) -> Tuple[np.ndarray, Dict[str, Any]]:
    if args.global_refine == "off":
        return initial_base_to_camera, {"enabled": False, "reason": "disabled"}

    if len(results) < 2 and args.global_refine == "auto":
        return initial_base_to_camera, {"enabled": False, "reason": "single_sample"}

    try:
        from scipy.optimize import least_squares
    except Exception as exc:
        if args.global_refine == "on":
            raise RuntimeError("global refinement requires scipy.optimize.least_squares") from exc
        return initial_base_to_camera, {"enabled": False, "reason": "scipy_unavailable"}

    initial_rvec, _ = cv2.Rodrigues(initial_base_to_camera[:3, :3])
    initial = np.concatenate([initial_rvec.reshape(3), initial_base_to_camera[:3, 3].reshape(3)])

    point_sets: List[np.ndarray] = []
    uv_sets: List[np.ndarray] = []
    sample_names: List[str] = []
    area_ratios: List[float] = []
    for item in results:
        if not item.accepted or item.base_to_board is None or item.corners_uv is None:
            continue
        point_sets.append(transform_points(item.base_to_board, board_points))
        uv_sets.append(np.asarray(item.corners_uv, dtype=np.float64).reshape(-1, 2))
        sample_names.append(item.sample_name)
        area_ratios.append(max(float(item.board_area_ratio), 1e-6))

    if not point_sets:
        return initial_base_to_camera, {"enabled": False, "reason": "no_refine_points"}

    median_area_ratio = float(np.median(np.asarray(area_ratios, dtype=np.float64))) if area_ratios else 1.0
    sample_weights = [
        float(np.clip(math.sqrt(area_ratio / max(median_area_ratio, 1e-6)), FIXED_REFINE_AREA_WEIGHT_MIN, FIXED_REFINE_AREA_WEIGHT_MAX))
        for area_ratio in area_ratios
    ]

    def residuals(x: np.ndarray, weighted: bool) -> np.ndarray:
        r_base_camera, _ = cv2.Rodrigues(x[:3].reshape(3, 1))
        t_base_camera = x[3:6].reshape(3)
        r_camera_base = r_base_camera.T
        t_camera_base = -r_camera_base @ t_base_camera
        rvec_camera_base, _ = cv2.Rodrigues(r_camera_base)
        values: List[np.ndarray] = []
        for points_base, observed_uv, sample_weight in zip(point_sets, uv_sets, sample_weights):
            projected, _ = cv2.projectPoints(
                points_base.astype(np.float64),
                rvec_camera_base,
                t_camera_base.reshape(3, 1),
                intrinsics.camera_matrix.astype(np.float64),
                intrinsics.dist_coeffs.astype(np.float64),
            )
            delta = projected.reshape(-1, 2) - observed_uv
            if weighted:
                delta = delta * float(sample_weight)
            values.append(delta.reshape(-1))
        return np.concatenate(values)

    def euclidean_rms_px(x: np.ndarray) -> float:
        raw = residuals(x, weighted=False).reshape(-1, 2)
        return float(np.sqrt(np.mean(np.sum(raw * raw, axis=1))))

    before_weighted = residuals(initial, weighted=True)
    fit = least_squares(
        lambda x: residuals(x, weighted=True),
        initial,
        loss=args.refine_loss,
        f_scale=float(args.loss_scale_px),
        max_nfev=int(args.max_refine_iterations),
    )
    after_weighted = residuals(fit.x, weighted=True)
    refined_rotation, _ = cv2.Rodrigues(fit.x[:3].reshape(3, 1))
    refined = make_transform(refined_rotation, fit.x[3:6])
    return refined, {
        "enabled": True,
        "success": bool(fit.success),
        "status": int(fit.status),
        "message": str(fit.message),
        "iterations": int(fit.nfev),
        "initial_rms_px": euclidean_rms_px(initial),
        "refined_rms_px": euclidean_rms_px(fit.x),
        "weighted_coordinate_initial_rms_px": float(np.sqrt(np.mean(before_weighted * before_weighted))),
        "weighted_coordinate_refined_rms_px": float(np.sqrt(np.mean(after_weighted * after_weighted))),
        "sample_weighting": {
            "mode": "sqrt_board_area_ratio_to_median",
            "median_board_area_ratio": median_area_ratio,
            "min_weight": FIXED_REFINE_AREA_WEIGHT_MIN,
            "max_weight": FIXED_REFINE_AREA_WEIGHT_MAX,
            "weights_by_sample": {name: float(weight) for name, weight in zip(sample_names, sample_weights)},
        },
    }


def mark_pose_filter_reasons(results: Sequence[PnpResult], inliers: Sequence[PnpResult]) -> None:
    inlier_ids = {id(item) for item in inliers}
    for item in results:
        if not item.accepted:
            item.pose_filter_reason = "not_pnp_accepted"
        elif id(item) in inlier_ids:
            item.pose_filter_reason = "ok"
        elif item.pose_filter_reason.startswith("final_rms_outlier"):
            continue
        else:
            item.pose_filter_reason = "pose_spread_outlier"


def filter_final_rms_inliers(inliers: Sequence[PnpResult], args: argparse.Namespace) -> Tuple[List[PnpResult], Dict[str, Any]]:
    max_final_rms = float(getattr(args, "max_final_rms_px", 0.0) or 0.0)
    if max_final_rms <= 0.0:
        for item in inliers:
            item.pose_filter_reason = "ok"
        return list(inliers), {"enabled": False, "reason": "disabled"}

    kept: List[PnpResult] = []
    rejected: List[PnpResult] = []
    for item in inliers:
        if math.isfinite(float(item.final_rms_px)) and float(item.final_rms_px) <= max_final_rms:
            kept.append(item)
        else:
            rejected.append(item)

    if not rejected:
        for item in inliers:
            item.pose_filter_reason = "ok"
        return list(inliers), {
            "enabled": True,
            "threshold_px": max_final_rms,
            "rejected_samples": [],
            "kept_samples": [item.sample_name for item in kept],
            "reason": "no_outliers",
        }

    if len(kept) < int(args.min_samples):
        for item in inliers:
            item.pose_filter_reason = "ok:min_samples_guard"
        return list(inliers), {
            "enabled": True,
            "threshold_px": max_final_rms,
            "rejected_samples": [
                {"name": item.sample_name, "final_rms_px": float(item.final_rms_px)} for item in rejected
            ],
            "kept_samples": [item.sample_name for item in inliers],
            "reason": "min_samples_guard",
        }

    for item in kept:
        item.pose_filter_reason = "ok"
    for item in rejected:
        item.pose_filter_reason = f"final_rms_outlier:{item.final_rms_px:.3f}px>{max_final_rms:.3f}px"
    return kept, {
        "enabled": True,
        "threshold_px": max_final_rms,
        "rejected_samples": [
            {"name": item.sample_name, "final_rms_px": float(item.final_rms_px)} for item in rejected
        ],
        "kept_samples": [item.sample_name for item in kept],
        "reason": "filtered",
    }


def draw_corner_debug(
    image_bgr: np.ndarray,
    corners_uv: Optional[np.ndarray],
    cols: int,
    rows: int,
    path: Path,
    title: str,
) -> None:
    image = image_bgr.copy()
    if corners_uv is not None:
        corner_array = corners_uv.reshape(-1, 1, 2).astype(np.float32)
        cv2.drawChessboardCorners(image, (cols, rows), corner_array, True)
        label_indices = [0, cols - 1, (rows - 1) * cols, cols * rows - 1, (rows * cols) // 2]
        for idx in label_indices:
            point = tuple(np.round(corners_uv[idx]).astype(int))
            cv2.circle(image, point, 7, (0, 0, 255), 2)
            cv2.putText(image, str(idx), (point[0] + 8, point[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 255), 2)
    cv2.putText(image, title, (18, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
    path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(path), image)


def draw_projection_debug(
    image_bgr: np.ndarray,
    detected_uv: np.ndarray,
    projected_uv: np.ndarray,
    cols: int,
    rows: int,
    path: Path,
    title: str,
) -> None:
    image = image_bgr.copy()
    label_indices = [0, cols - 1, (rows - 1) * cols, cols * rows - 1, (rows * cols) // 2]
    for idx, point in enumerate(projected_uv):
        p = tuple(np.round(point).astype(int))
        cv2.circle(image, p, 4, (0, 255, 0), -1)
        if idx in label_indices:
            cv2.putText(image, f"P{idx}", (p[0] + 6, p[1] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 180, 0), 2)
    for idx, point in enumerate(detected_uv):
        p = tuple(np.round(point).astype(int))
        cv2.circle(image, p, 5, (0, 0, 255), 2)
        if idx in label_indices:
            cv2.putText(image, f"D{idx}", (p[0] + 6, p[1] + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 0, 255), 2)
    for projected, detected in zip(projected_uv, detected_uv):
        cv2.line(image, tuple(np.round(projected).astype(int)), tuple(np.round(detected).astype(int)), (255, 255, 0), 1)
    cv2.putText(image, title, (18, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
    path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(path), image)


def collect_ros_samples(args: argparse.Namespace, intrinsics: Optional[Intrinsics], base_to_board: np.ndarray) -> Tuple[List[Sample], Intrinsics]:
    try:
        import rclpy
        from cv_bridge import CvBridge
        from rclpy.node import Node
        from sensor_msgs.msg import CameraInfo
        from sensor_msgs.msg import Image as ROSImage
    except Exception as exc:
        raise RuntimeError("ROS mode requires rclpy, sensor_msgs, and cv_bridge") from exc

    qos_profile = get_ros_qos_profile(args.camera_qos)

    class Collector(Node):
        def __init__(self) -> None:
            super().__init__("pnp_chessboard_extrinsic_collector")
            self.bridge = CvBridge()
            self.intrinsics = intrinsics
            self.samples: List[Sample] = []
            self.last_capture = 0.0
            self.skipped_count = 0
            self.skip_reasons: Dict[str, int] = {}
            self.create_subscription(ROSImage, args.image_topic, self.image_callback, qos_profile)
            if self.intrinsics is None:
                self.create_subscription(CameraInfo, args.camera_info_topic, self.info_callback, qos_profile)
            self.get_logger().info(
                f"camera_profile={args.camera_profile} image_topic={args.image_topic} qos={args.camera_qos}"
            )
            if self.intrinsics is None:
                self.get_logger().info(f"camera_info_topic={args.camera_info_topic}")

        def info_callback(self, msg: Any) -> None:
            if self.intrinsics is not None:
                return
            k = list(msg.k)
            if len(k) >= 9 and k[0] > 0.0 and k[4] > 0.0:
                camera_matrix = np.array([[k[0], 0.0, k[2]], [0.0, k[4], k[5]], [0.0, 0.0, 1.0]], dtype=np.float64)
                dist_coeffs = np.asarray(list(msg.d), dtype=np.float64).reshape(-1)
                if dist_coeffs.size == 0:
                    dist_coeffs = np.zeros((5,), dtype=np.float64)
                self.intrinsics = Intrinsics(
                    camera_matrix=camera_matrix,
                    dist_coeffs=dist_coeffs,
                    image_width=int(getattr(msg, "width", 0)) or None,
                    image_height=int(getattr(msg, "height", 0)) or None,
                    source=f"ROS:{args.camera_info_topic}",
                )
                self.get_logger().info(
                    f"CameraInfo loaded fx={k[0]:.3f} fy={k[4]:.3f} cx={k[2]:.3f} cy={k[5]:.3f}"
                )

        def image_callback(self, msg: Any) -> None:
            if self.intrinsics is None:
                return
            if len(self.samples) >= int(args.frames):
                return
            now = time.monotonic()
            if now - self.last_capture < float(args.sample_period_sec):
                return
            image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            corners, _raw, detector_name, area = detect_chessboard(
                image,
                args.cols,
                args.rows,
                args.detector,
                args.corner_order,
            )
            metrics = chessboard_quality_metrics(image, corners, area)
            probe = argparse.Namespace(
                board_area_ratio=metrics["board_area_ratio"],
                min_corner_margin_px=metrics["min_corner_margin_px"],
                sharpness_laplacian_var=metrics["sharpness_laplacian_var"],
            )
            reject_reason = None
            if corners is None:
                reject_reason = "chessboard_not_found"
            elif metrics["board_area_px2"] < float(args.min_board_area_px):
                reject_reason = (
                    f"board_area_too_small:{metrics['board_area_px2']:.1f}px2"
                    f"<threshold:{float(args.min_board_area_px):.1f}px2"
                )
            else:
                reject_reason = quality_rejection_reason(probe, args)
            if reject_reason is not None:
                self.skipped_count += 1
                reason_key = reject_reason.split(":", 1)[0]
                self.skip_reasons[reason_key] = int(self.skip_reasons.get(reason_key, 0)) + 1
                self.get_logger().info(
                    f"skipped frame: {reject_reason}, detector={detector_name or '-'}, "
                    f"area_ratio={metrics['board_area_ratio']:.4f}, sharpness={metrics['sharpness_laplacian_var']:.1f}"
                )
                return
            sample_index = len(self.samples) + 1
            self.samples.append(
                Sample(
                    name=f"ros_{sample_index:03d}",
                    image_bgr=image,
                    image_path=None,
                    base_to_board=base_to_board,
                )
            )
            self.last_capture = now
            self.get_logger().info(f"captured frame {sample_index}/{int(args.frames)}")

    rclpy.init(args=None)
    node = Collector()
    deadline = time.monotonic() + float(args.wait_sec)
    try:
        while rclpy.ok() and time.monotonic() < deadline and len(node.samples) < int(args.frames):
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.intrinsics is None:
            raise RuntimeError("Timed out waiting for CameraInfo")
        if not node.samples:
            raise RuntimeError(
                "No accepted RGB frames before timeout; "
                f"skipped={node.skipped_count}, skip_reasons={node.skip_reasons}. "
                "Check chessboard visibility/size or relax quality gates explicitly for diagnostics."
            )
        return node.samples, node.intrinsics
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def collect_ros_image_samples(args: argparse.Namespace, base_to_board: np.ndarray) -> List[Sample]:
    try:
        import rclpy
        from cv_bridge import CvBridge
        from rclpy.node import Node
        from sensor_msgs.msg import Image as ROSImage
    except Exception as exc:
        raise RuntimeError("ROS image capture requires rclpy, sensor_msgs, and cv_bridge") from exc

    qos_profile = get_ros_qos_profile(args.camera_qos)

    class ImageCollector(Node):
        def __init__(self) -> None:
            super().__init__("pnp_chessboard_image_collector")
            self.bridge = CvBridge()
            self.samples: List[Sample] = []
            self.last_capture = 0.0
            self.skipped_count = 0
            self.skip_reasons: Dict[str, int] = {}
            self.create_subscription(ROSImage, args.image_topic, self.image_callback, qos_profile)
            self.get_logger().info(
                f"camera_profile={args.camera_profile} image_topic={args.image_topic} qos={args.camera_qos}"
            )

        def image_callback(self, msg: Any) -> None:
            if len(self.samples) >= int(args.frames):
                return
            now = time.monotonic()
            if now - self.last_capture < float(args.sample_period_sec):
                return
            image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            corners, _raw, detector_name, area = detect_chessboard(
                image,
                args.cols,
                args.rows,
                args.detector,
                args.corner_order,
            )
            metrics = chessboard_quality_metrics(image, corners, area)
            probe = argparse.Namespace(
                board_area_ratio=metrics["board_area_ratio"],
                min_corner_margin_px=metrics["min_corner_margin_px"],
                sharpness_laplacian_var=metrics["sharpness_laplacian_var"],
            )
            reject_reason = None
            if corners is None:
                reject_reason = "chessboard_not_found"
            elif metrics["board_area_px2"] < float(args.min_board_area_px):
                reject_reason = (
                    f"board_area_too_small:{metrics['board_area_px2']:.1f}px2"
                    f"<threshold:{float(args.min_board_area_px):.1f}px2"
                )
            else:
                reject_reason = quality_rejection_reason(probe, args)
            if reject_reason is not None:
                self.skipped_count += 1
                reason_key = reject_reason.split(":", 1)[0]
                self.skip_reasons[reason_key] = int(self.skip_reasons.get(reason_key, 0)) + 1
                self.get_logger().info(
                    f"skipped frame: {reject_reason}, detector={detector_name or '-'}, "
                    f"area_ratio={metrics['board_area_ratio']:.4f}, sharpness={metrics['sharpness_laplacian_var']:.1f}"
                )
                return
            sample_index = len(self.samples) + 1
            self.samples.append(
                Sample(
                    name=f"ros_{sample_index:03d}",
                    image_bgr=image,
                    image_path=None,
                    base_to_board=base_to_board,
                )
            )
            self.last_capture = now
            self.get_logger().info(f"captured frame {sample_index}/{int(args.frames)}")

    rclpy.init(args=None)
    node = ImageCollector()
    deadline = time.monotonic() + float(args.wait_sec)
    try:
        while rclpy.ok() and time.monotonic() < deadline and len(node.samples) < int(args.frames):
            rclpy.spin_once(node, timeout_sec=0.1)
        if not node.samples:
            raise RuntimeError(
                "No accepted RGB frames before timeout; "
                f"skipped={node.skipped_count}, skip_reasons={node.skip_reasons}. "
                "Check chessboard visibility/size or relax quality gates explicitly for diagnostics."
            )
        return node.samples
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def build_result_yaml(
    all_results: Sequence[PnpResult],
    inliers: Sequence[PnpResult],
    reference_to_camera_optical: np.ndarray,
    reference_to_board: np.ndarray,
    reference_to_board_source: str,
    reference_frame: str,
    board_points: np.ndarray,
    intrinsics: Intrinsics,
    args: argparse.Namespace,
    refine_info: Dict[str, Any],
) -> Dict[str, Any]:
    link_to_optical = ros_link_to_optical_transform()
    reference_to_camera_link = reference_to_camera_optical @ invert_transform(link_to_optical)
    free_board_mode = reference_frame == "chessboard"

    accepted_rms = [float(item.pnp_rms_px) for item in all_results if item.accepted]
    final_rms = [float(item.final_rms_px) for item in inliers if math.isfinite(float(item.final_rms_px))]
    translations = np.asarray([item.base_to_camera[:3, 3] for item in inliers if item.base_to_camera is not None], dtype=np.float64)
    spread_m = {}
    if translations.size:
        median_t = np.median(translations, axis=0)
        distances = np.linalg.norm(translations - median_t.reshape(1, 3), axis=1)
        spread_m = {
            "median_xyz_m": [float(v) for v in median_t],
            "max_distance_from_median_m": float(np.max(distances)),
            "median_distance_from_median_m": float(np.median(distances)),
        }

    per_sample = []
    inlier_ids = {id(item) for item in inliers}
    for item in all_results:
        node: Dict[str, Any] = {
            "name": item.sample_name,
            "accepted": bool(id(item) in inlier_ids),
            "initially_accepted": bool(item.accepted),
            "reason": item.reason,
            "detector": item.detector,
            "board_area_px2": float(item.board_area_px),
            "board_area_ratio": float(item.board_area_ratio),
            "min_corner_margin_px": float(item.min_corner_margin_px),
            "sharpness_laplacian_var": float(item.sharpness_laplacian_var),
            "quality_score": float(item.quality_score),
            "pnp_method": item.pnp_method,
            "pnp_rms_px": None if not math.isfinite(float(item.pnp_rms_px)) else float(item.pnp_rms_px),
            "final_rms_px": None if not math.isfinite(float(item.final_rms_px)) else float(item.final_rms_px),
            "pose_filter_reason": item.pose_filter_reason,
            "final_reprojection_error_px": reprojection_error_stats(
                item,
                board_points,
                reference_to_camera_optical,
                intrinsics,
            ),
            "board_to_camera_z_m": None if not math.isfinite(float(item.board_to_camera_z_m)) else float(item.board_to_camera_z_m),
            "image_path": str(item.image_path) if item.image_path else "",
        }
        if item.base_to_board is not None:
            node["reference_to_board"] = transform_to_yaml_node(item.base_to_board)
            if reference_frame == "base_link":
                node["base_to_board"] = transform_to_yaml_node(item.base_to_board)
        if item.camera_to_board is not None:
            node["camera_to_board_pnp"] = transform_to_yaml_node(item.camera_to_board)
        if item.base_to_camera is not None:
            node["reference_to_camera_from_sample"] = transform_to_yaml_node(item.base_to_camera)
            if reference_frame == "base_link":
                node["base_to_camera_from_sample"] = transform_to_yaml_node(item.base_to_camera)
            elif reference_frame == "chessboard":
                node["chessboard_to_camera_from_sample"] = transform_to_yaml_node(item.base_to_camera)
        per_sample.append(node)

    data: Dict[str, Any] = {
        "created_unix_time": float(time.time()),
        "created_iso8601": _now_iso(),
        "method": "free_board_chessboard_solvepnp" if free_board_mode else "known_base_to_board_chessboard_solvepnp",
        "calibration_mode": "free_board" if free_board_mode else "known_base_to_board",
        "reference_frame": reference_frame,
        "notes": [
            "OpenCV solvePnP camera frame is treated as the ROS optical camera frame.",
            "Board frame origin is the chessboard center.",
            "Board corner 0 has positive board x/y; x decreases by row index and y decreases by column index.",
            (
                "Free-board mode estimates camera pose in the chessboard frame only; it does not estimate "
                "base_link camera extrinsics."
            )
            if free_board_mode
            else "This run assumes the chessboard stayed fixed at one measured base_to_board pose.",
        ],
        "pattern": {
            "inner_corners": [int(args.cols), int(args.rows)],
            "square_size_m": float(args.square_size_m),
            "board_frame": (
                "origin at chessboard center; +z normal follows the selected corner order; "
                "corner 0 has positive x/y; x decreases by row and y decreases by column"
            ),
            "corner_order": args.corner_order,
            "expected_camera_side": args.camera_on_board_side,
        },
        "sample_filters": {
            "min_board_area_px2": float(args.min_board_area_px),
            "min_board_area_ratio": float(args.min_board_area_ratio),
            "min_corner_margin_px": float(args.min_corner_margin_px),
            "min_sharpness_laplacian": float(args.min_sharpness_laplacian),
            "max_pnp_rms_px": float(args.max_pnp_rms_px),
            "max_final_rms_px": float(args.max_final_rms_px),
            "pose_outlier_m": float(args.pose_outlier_m),
            "pose_outlier_deg": float(args.pose_outlier_deg),
        },
        "reference_to_board": transform_with_source_to_yaml_node(reference_to_board, reference_to_board_source),
        "reference_to_board_measurement": getattr(args, "reference_to_board_measurement", {}),
        "camera_intrinsics": {
            "source": intrinsics.source,
            "image_width": intrinsics.image_width,
            "image_height": intrinsics.image_height,
            "camera_matrix": [[float(v) for v in row] for row in intrinsics.camera_matrix],
            "dist_coeffs": [float(v) for v in intrinsics.dist_coeffs.reshape(-1)],
        },
        "quality": {
            "total_samples": int(len(all_results)),
            "accepted_after_pnp_filter": int(len([item for item in all_results if item.accepted])),
            "accepted_after_pose_filter": int(len(inliers)),
            "median_pnp_rms_px": None if not accepted_rms else float(np.median(np.asarray(accepted_rms))),
            "median_final_rms_px": None if not final_rms else float(np.median(np.asarray(final_rms))),
            "max_final_rms_px": None if not final_rms else float(np.max(np.asarray(final_rms))),
            "board_area_ratio": numeric_stats([item.board_area_ratio for item in all_results if item.accepted]),
            "corner_margin_px": numeric_stats([item.min_corner_margin_px for item in all_results if item.accepted]),
            "sharpness_laplacian_var": numeric_stats([item.sharpness_laplacian_var for item in all_results if item.accepted]),
            "quality_score": numeric_stats([item.quality_score for item in all_results if item.accepted]),
            "pose_spread": spread_m,
            "global_refinement": refine_info,
        },
        "estimated_camera_optical_in_reference": transform_to_yaml_node(reference_to_camera_optical),
        "estimated_camera_link_in_reference": transform_to_yaml_node(reference_to_camera_link),
        "per_sample": per_sample,
    }
    if reference_frame == "base_link":
        data["assumed_base_to_board"] = transform_with_source_to_yaml_node(reference_to_board, reference_to_board_source)
        data["estimated_camera_optical_in_base"] = transform_to_yaml_node(reference_to_camera_optical)
        data["estimated_camera_link_in_base"] = transform_to_yaml_node(reference_to_camera_link)
    elif reference_frame == "chessboard":
        data["estimated_camera_optical_in_chessboard"] = transform_to_yaml_node(reference_to_camera_optical)
        data["estimated_camera_link_in_chessboard"] = transform_to_yaml_node(reference_to_camera_link)
        data["estimated_chessboard_in_camera_optical"] = transform_to_yaml_node(invert_transform(reference_to_camera_optical))
    return data


def write_debug_images(
    results: Sequence[PnpResult],
    samples_by_name: Dict[str, Sample],
    board_points: np.ndarray,
    base_to_camera: np.ndarray,
    intrinsics: Intrinsics,
    args: argparse.Namespace,
) -> None:
    if args.no_debug_images:
        return
    debug_dir = Path(args.debug_dir).expanduser().resolve()
    debug_dir.mkdir(parents=True, exist_ok=True)
    for item in results:
        sample = samples_by_name.get(item.sample_name)
        if sample is None:
            continue
        safe_name = "".join(ch if ch.isalnum() or ch in ("-", "_") else "_" for ch in item.sample_name)
        draw_corner_debug(
            sample.image_bgr,
            item.corners_uv,
            args.cols,
            args.rows,
            debug_dir / f"{safe_name}_corners.jpg",
            f"{item.sample_name} {item.reason}",
        )
        if item.corners_uv is not None and item.base_to_board is not None:
            projected = project_board_from_base_pose(board_points, item.base_to_board, base_to_camera, intrinsics)
            rms = final_rms_for_result(item, board_points, base_to_camera, intrinsics)
            draw_projection_debug(
                sample.image_bgr,
                item.corners_uv,
                projected,
                args.cols,
                args.rows,
                debug_dir / f"{safe_name}_projection.jpg",
                f"{item.sample_name} final_rms={rms:.3f}px",
            )


def process_intrinsics_sample(
    sample: Sample,
    args: argparse.Namespace,
) -> IntrinsicsViewResult:
    result = IntrinsicsViewResult(
        sample_name=sample.name,
        accepted=False,
        reason="not_processed",
        image_path=sample.image_path,
    )
    corners, raw, detector_name, area = detect_chessboard(
        sample.image_bgr,
        args.cols,
        args.rows,
        args.detector,
        args.corner_order,
    )
    result.raw_corners_uv = raw
    result.corners_uv = corners
    result.detector = detector_name
    assign_chessboard_quality(result, sample.image_bgr, corners, area)
    if corners is None:
        result.reason = "chessboard_not_found"
        return result
    if result.board_area_px < float(args.min_board_area_px):
        result.reason = f"board_area_too_small:{result.board_area_px:.1f}px2<threshold:{float(args.min_board_area_px):.1f}px2"
        return result
    quality_reason = quality_rejection_reason(result, args)
    if quality_reason is not None:
        result.reason = quality_reason
        return result
    result.accepted = True
    result.reason = "ok"
    return result


def build_intrinsics_object_points(cols: int, rows: int, square_size_m: float) -> np.ndarray:
    points = np.zeros((rows * cols, 3), dtype=np.float32)
    grid = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2).astype(np.float32)
    points[:, :2] = grid * float(square_size_m)
    return points


def calibrate_intrinsics_from_views(
    results: Sequence[IntrinsicsViewResult],
    samples_by_name: Dict[str, Sample],
    args: argparse.Namespace,
) -> Tuple[Intrinsics, float, List[IntrinsicsViewResult], Dict[str, Any]]:
    accepted = [item for item in results if item.accepted and item.corners_uv is not None]
    if len(accepted) < int(args.intrinsics_min_samples):
        raise RuntimeError(f"Only {len(accepted)} accepted intrinsic views; need at least {int(args.intrinsics_min_samples)}")

    image_shapes = {
        (int(samples_by_name[item.sample_name].image_bgr.shape[1]), int(samples_by_name[item.sample_name].image_bgr.shape[0]))
        for item in accepted
        if item.sample_name in samples_by_name
    }
    if len(image_shapes) != 1:
        raise RuntimeError(f"Intrinsic calibration needs one image size, got: {sorted(image_shapes)}")
    image_size = next(iter(image_shapes))
    object_template = build_intrinsics_object_points(args.cols, args.rows, args.square_size_m)

    if args.distortion_model == "equidistant":
        object_points = [object_template.reshape(1, -1, 3).astype(np.float64) for _ in accepted]
        image_points = [item.corners_uv.reshape(1, -1, 2).astype(np.float64) for item in accepted]
        camera_matrix = np.zeros((3, 3), dtype=np.float64)
        dist_coeffs = np.zeros((4, 1), dtype=np.float64)
        flags = cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_CHECK_COND | cv2.fisheye.CALIB_FIX_SKEW
        criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-6)
        rms, camera_matrix, dist_coeffs, rvecs, tvecs = cv2.fisheye.calibrate(
            object_points,
            image_points,
            image_size,
            camera_matrix,
            dist_coeffs,
            None,
            None,
            flags=flags,
            criteria=criteria,
        )
        projection_model = "opencv_fisheye"
    else:
        object_points = [object_template.astype(np.float32) for _ in accepted]
        image_points = [item.corners_uv.astype(np.float32) for item in accepted]
        flags = 0
        if args.distortion_model == "rational_polynomial":
            flags |= cv2.CALIB_RATIONAL_MODEL
        criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-6)
        rms, camera_matrix, dist_coeffs, rvecs, tvecs = cv2.calibrateCamera(
            object_points,
            image_points,
            image_size,
            None,
            None,
            flags=flags,
            criteria=criteria,
        )
        projection_model = "opencv_pinhole"

    dist_flat = np.asarray(dist_coeffs, dtype=np.float64).reshape(-1)
    intrinsics = Intrinsics(
        camera_matrix=np.asarray(camera_matrix, dtype=np.float64).reshape(3, 3),
        dist_coeffs=dist_flat,
        image_width=int(image_size[0]),
        image_height=int(image_size[1]),
        source=f"calibrated:{args.camera_profile}:{args.distortion_model}",
    )

    per_view_errors: List[float] = []
    object_points_3d = object_template.astype(np.float64)
    for item, rvec, tvec in zip(accepted, rvecs, tvecs):
        if args.distortion_model == "equidistant":
            projected, _ = cv2.fisheye.projectPoints(
                object_points_3d.reshape(1, -1, 3),
                np.asarray(rvec, dtype=np.float64).reshape(3, 1),
                np.asarray(tvec, dtype=np.float64).reshape(3, 1),
                intrinsics.camera_matrix,
                intrinsics.dist_coeffs.reshape(4, 1),
            )
            projected_uv = projected.reshape(-1, 2)
        else:
            projected, _ = cv2.projectPoints(
                object_points_3d,
                np.asarray(rvec, dtype=np.float64).reshape(3, 1),
                np.asarray(tvec, dtype=np.float64).reshape(3, 1),
                intrinsics.camera_matrix,
                intrinsics.dist_coeffs,
            )
            projected_uv = projected.reshape(-1, 2)
        observed = np.asarray(item.corners_uv, dtype=np.float64).reshape(-1, 2)
        view_rms = float(np.sqrt(np.mean(np.sum((projected_uv - observed) ** 2, axis=1))))
        item.reprojection_rms_px = view_rms
        item.rvec = np.asarray(rvec, dtype=np.float64).reshape(3, 1)
        item.tvec = np.asarray(tvec, dtype=np.float64).reshape(3, 1)
        per_view_errors.append(view_rms)

    stats = {
        "projection_model": projection_model,
        "opencv_rms_px": float(rms),
        "median_view_rms_px": float(np.median(np.asarray(per_view_errors))),
        "max_view_rms_px": float(np.max(np.asarray(per_view_errors))),
        "min_view_rms_px": float(np.min(np.asarray(per_view_errors))),
    }
    return intrinsics, float(rms), accepted, stats


def write_intrinsics_debug_images(results: Sequence[IntrinsicsViewResult], samples_by_name: Dict[str, Sample], args: argparse.Namespace) -> None:
    if args.no_debug_images:
        return
    debug_dir = Path(args.debug_dir).expanduser().resolve()
    debug_dir.mkdir(parents=True, exist_ok=True)
    for item in results:
        sample = samples_by_name.get(item.sample_name)
        if sample is None:
            continue
        safe_name = "".join(ch if ch.isalnum() or ch in ("-", "_") else "_" for ch in item.sample_name)
        title = f"{item.sample_name} {item.reason}"
        if math.isfinite(float(item.reprojection_rms_px)):
            title += f" rms={item.reprojection_rms_px:.3f}px"
        draw_corner_debug(
            sample.image_bgr,
            item.corners_uv,
            args.cols,
            args.rows,
            debug_dir / f"{safe_name}_corners.jpg",
            title,
        )


def camera_info_yaml_matrix(rows: int, cols: int, data: Sequence[float]) -> Dict[str, Any]:
    return {
        "rows": int(rows),
        "cols": int(cols),
        "data": [float(v) for v in data],
    }


def build_intrinsics_yaml(
    results: Sequence[IntrinsicsViewResult],
    accepted: Sequence[IntrinsicsViewResult],
    intrinsics: Intrinsics,
    args: argparse.Namespace,
    stats: Dict[str, Any],
) -> Dict[str, Any]:
    k = intrinsics.camera_matrix.reshape(9)
    projection = np.zeros((3, 4), dtype=np.float64)
    projection[:3, :3] = intrinsics.camera_matrix
    per_view = []
    accepted_ids = {id(item) for item in accepted}
    for item in results:
        per_view.append(
            {
                "name": item.sample_name,
                "accepted": bool(id(item) in accepted_ids),
                "initially_accepted": bool(item.accepted),
                "reason": item.reason,
                "detector": item.detector,
                "board_area_px2": float(item.board_area_px),
                "board_area_ratio": float(item.board_area_ratio),
                "min_corner_margin_px": float(item.min_corner_margin_px),
                "sharpness_laplacian_var": float(item.sharpness_laplacian_var),
                "quality_score": float(item.quality_score),
                "reprojection_rms_px": None
                if not math.isfinite(float(item.reprojection_rms_px))
                else float(item.reprojection_rms_px),
                "image_path": str(item.image_path) if item.image_path else "",
            }
        )
    return {
        "created_unix_time": float(time.time()),
        "created_iso8601": _now_iso(),
        "method": "chessboard_camera_intrinsics",
        "camera_profile": args.camera_profile,
        "camera_name": args.camera_name,
        "image_width": int(intrinsics.image_width or 0),
        "image_height": int(intrinsics.image_height or 0),
        "camera_matrix": camera_info_yaml_matrix(3, 3, k),
        "distortion_model": args.distortion_model,
        "distortion_coefficients": camera_info_yaml_matrix(1, int(intrinsics.dist_coeffs.size), intrinsics.dist_coeffs),
        "rectification_matrix": camera_info_yaml_matrix(3, 3, np.eye(3, dtype=np.float64).reshape(9)),
        "projection_matrix": camera_info_yaml_matrix(3, 4, projection.reshape(12)),
        "K": [float(v) for v in k],
        "D": [float(v) for v in intrinsics.dist_coeffs.reshape(-1)],
        "R": [float(v) for v in np.eye(3, dtype=np.float64).reshape(9)],
        "P": [float(v) for v in projection.reshape(12)],
        "fx": float(intrinsics.camera_matrix[0, 0]),
        "fy": float(intrinsics.camera_matrix[1, 1]),
        "cx": float(intrinsics.camera_matrix[0, 2]),
        "cy": float(intrinsics.camera_matrix[1, 2]),
        "pattern": {
            "inner_corners": [int(args.cols), int(args.rows)],
            "square_size_m": float(args.square_size_m),
            "corner_order": args.corner_order,
        },
        "sample_filters": {
            "min_board_area_px2": float(args.min_board_area_px),
            "min_board_area_ratio": float(args.min_board_area_ratio),
            "min_corner_margin_px": float(args.min_corner_margin_px),
            "min_sharpness_laplacian": float(args.min_sharpness_laplacian),
        },
        "input": {
            "image_topic": args.image_topic,
            "camera_info_topic": args.camera_info_topic,
            "camera_qos": args.camera_qos,
            "offline_images": [str(path) for path in expand_image_inputs(args.images)] if args.images else [],
        },
        "quality": {
            "total_samples": int(len(results)),
            "accepted_samples": int(len(accepted)),
            "board_area_ratio": numeric_stats([item.board_area_ratio for item in accepted]),
            "corner_margin_px": numeric_stats([item.min_corner_margin_px for item in accepted]),
            "sharpness_laplacian_var": numeric_stats([item.sharpness_laplacian_var for item in accepted]),
            "quality_score": numeric_stats([item.quality_score for item in accepted]),
            **stats,
        },
        "per_view": per_view,
    }


def print_intrinsics_summary(output_yaml: Path, intrinsics: Intrinsics, accepted: Sequence[IntrinsicsViewResult], stats: Dict[str, Any]) -> None:
    print("\n========== Intrinsics Calibration Summary ==========", flush=True)
    print(f"samples: accepted={len(accepted)}", flush=True)
    print(f"image_size: {intrinsics.image_width}x{intrinsics.image_height}", flush=True)
    print(
        "intrinsics: "
        f"fx={intrinsics.camera_matrix[0,0]:.6f}, fy={intrinsics.camera_matrix[1,1]:.6f}, "
        f"cx={intrinsics.camera_matrix[0,2]:.6f}, cy={intrinsics.camera_matrix[1,2]:.6f}",
        flush=True,
    )
    print(f"dist_coeffs: {format_vec(intrinsics.dist_coeffs.reshape(-1), 9)}", flush=True)
    print(
        f"rms: opencv={float(stats['opencv_rms_px']):.6f}px "
        f"median_view={float(stats['median_view_rms_px']):.6f}px "
        f"max_view={float(stats['max_view_rms_px']):.6f}px",
        flush=True,
    )
    print(f"wrote: {output_yaml}", flush=True)


def run_intrinsics_calibration(args: argparse.Namespace) -> int:
    samples = load_image_samples(args, np.eye(4, dtype=np.float64))
    if not samples:
        samples = collect_ros_image_samples(args, np.eye(4, dtype=np.float64))

    print("[INFO] Intrinsics calibration input", flush=True)
    print(f"  samples={len(samples)}", flush=True)
    print(f"  camera_profile={args.camera_profile}", flush=True)
    print(f"  image_topic={args.image_topic}, qos={args.camera_qos}", flush=True)
    print(f"  board={args.cols}x{args.rows}, square={args.square_size_m:.6f} m", flush=True)
    print(f"  distortion_model={args.distortion_model}", flush=True)

    results: List[IntrinsicsViewResult] = []
    for sample in samples:
        item = process_intrinsics_sample(sample, args)
        results.append(item)
        status = "OK" if item.accepted else "REJECT"
        print(
            f"[{status}] {sample.name}: reason={item.reason}, detector={item.detector or '-'}, "
            f"area={item.board_area_px:.1f}px2, area_ratio={item.board_area_ratio:.4f}, "
            f"sharpness={item.sharpness_laplacian_var:.1f}",
            flush=True,
        )

    samples_by_name = {sample.name: sample for sample in samples}
    intrinsics, _rms, accepted, stats = calibrate_intrinsics_from_views(results, samples_by_name, args)
    write_intrinsics_debug_images(results, samples_by_name, args)

    output_yaml = Path(args.output_yaml).expanduser().resolve()
    output_yaml.parent.mkdir(parents=True, exist_ok=True)
    result_yaml = build_intrinsics_yaml(results, accepted, intrinsics, args, stats)
    with output_yaml.open("w", encoding="utf-8") as handle:
        yaml.safe_dump(result_yaml, handle, allow_unicode=True, sort_keys=False)
    print_intrinsics_summary(output_yaml, intrinsics, accepted, stats)
    return 0


def print_pose_summary(label: str, transform: np.ndarray) -> None:
    xyz = transform[:3, 3]
    rpy = matrix_to_rpy(transform[:3, :3])
    quat = matrix_to_quat_xyzw(transform[:3, :3])
    print(f"{label} xyz_m: {format_vec(xyz)}", flush=True)
    print(f"{label} rpy_rad: {format_vec(rpy, 9)}", flush=True)
    print(f"{label} quat_xyzw: {format_vec(quat, 9)}", flush=True)


def print_summary(
    output_yaml: Path,
    all_results: Sequence[PnpResult],
    inliers: Sequence[PnpResult],
    transform: np.ndarray,
    reference_frame: str,
) -> None:
    accepted = [item for item in all_results if item.accepted]
    reference_to_camera_optical = transform
    reference_to_camera_link = reference_to_camera_optical @ invert_transform(ros_link_to_optical_transform())
    print("\n========== Calibration Summary ==========", flush=True)
    print(f"reference_frame: {reference_frame}", flush=True)
    print(f"samples: total={len(all_results)}, pnp_ok={len(accepted)}, pose_inliers={len(inliers)}", flush=True)
    if accepted:
        print(f"median PnP RMS: {float(np.median([item.pnp_rms_px for item in accepted])):.4f} px", flush=True)
    if inliers and all(math.isfinite(float(item.final_rms_px)) for item in inliers):
        print(f"median final RMS: {float(np.median([item.final_rms_px for item in inliers])):.4f} px", flush=True)
    print_pose_summary(f"{reference_frame} -> camera_link", reference_to_camera_link)
    print_pose_summary(f"{reference_frame} -> camera_optical", reference_to_camera_optical)
    if reference_frame == "base_link":
        print("base_link camera result:", flush=True)
        print(f"  camera_link_xyz_m: {format_vec(reference_to_camera_link[:3, 3])}", flush=True)
        print(f"  camera_link_rpy_rad: {format_vec(matrix_to_rpy(reference_to_camera_link[:3, :3]), 9)}", flush=True)
        print(f"  camera_optical_xyz_m: {format_vec(reference_to_camera_optical[:3, 3])}", flush=True)
        print(f"  camera_optical_rpy_rad: {format_vec(matrix_to_rpy(reference_to_camera_optical[:3, :3]), 9)}", flush=True)
        print(f"URDF link origin: {format_urdf_origin(reference_to_camera_link)}", flush=True)
        print(f"URDF optical origin: {format_urdf_origin(reference_to_camera_optical)}", flush=True)
    else:
        print("base_link extrinsic: unavailable without a known base_link -> chessboard pose", flush=True)
    print(f"wrote: {output_yaml}", flush=True)


def run_self_test() -> int:
    intr = Intrinsics(
        camera_matrix=np.array([[620.0, 0.0, 320.0], [0.0, 618.0, 240.0], [0.0, 0.0, 1.0]], dtype=np.float64),
        dist_coeffs=np.zeros((5,), dtype=np.float64),
        source="self_test",
    )
    class Args:
        cols = 9
        rows = 6
        square_size_m = 0.025

    board_points = build_board_points(Args.cols, Args.rows, Args.square_size_m)
    base_to_board = make_transform(rpy_to_matrix(0.0, 0.0, 0.0), [0.04, -0.0425, 0.10])
    rotation_base_camera = np.array(
        [[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]],
        dtype=np.float64,
    )
    expected_base_to_camera = make_transform(rotation_base_camera, [0.14, 0.02, 0.96])
    camera_to_board = invert_transform(expected_base_to_camera) @ base_to_board
    board_in_camera = transform_points(camera_to_board, board_points)
    corners = project_camera_points(board_in_camera, intr)
    solved_camera_to_board, rms, _method = solve_board_pose_pnp(board_points, corners, intr, "positive")
    solved_base_to_camera = base_to_board @ invert_transform(solved_camera_to_board)
    translation_error = float(np.linalg.norm(solved_base_to_camera[:3, 3] - expected_base_to_camera[:3, 3]))
    rotation_error = rotation_angle_deg(solved_base_to_camera[:3, :3], expected_base_to_camera[:3, :3])
    board_side_z = board_to_camera_z_m(solved_camera_to_board)
    measured_indices = [0, Args.cols - 1, Args.cols * (Args.rows - 1), Args.cols * Args.rows - 1]
    measured_board_points = np.asarray([board_points[index] for index in measured_indices], dtype=np.float64)
    measured_base_points = transform_points(base_to_board, measured_board_points)
    solved_base_to_board, board_fit_stats = estimate_transform_from_correspondences(measured_board_points, measured_base_points)
    board_fit_translation_error = float(np.linalg.norm(solved_base_to_board[:3, 3] - base_to_board[:3, 3]))
    board_fit_rotation_error = rotation_angle_deg(solved_base_to_board[:3, :3], base_to_board[:3, :3])
    print(
        f"self-test rms={rms:.8f}px translation_error={translation_error:.10f}m "
        f"rotation_error={rotation_error:.10f}deg board_fit_rms={board_fit_stats['rms_m']:.10f}m",
        flush=True,
    )
    print(f"self-test board_to_camera_z={board_side_z:.10f}m")
    if (
        translation_error > 1e-7
        or rotation_error > 1e-5
        or board_side_z <= 0.0
        or board_fit_translation_error > 1e-10
        or board_fit_rotation_error > 1e-8
    ):
        return 1
    return 0


def apply_fixed_defaults(args: argparse.Namespace) -> argparse.Namespace:
    args = apply_camera_profile(args)
    if args.output_yaml is None:
        args.output_yaml = str(DEFAULT_INTRINSICS_OUTPUT if args.mode == "intrinsics" else DEFAULT_OUTPUT)
    if args.debug_dir is None:
        args.debug_dir = str(DEFAULT_INTRINSICS_DEBUG_DIR if args.mode == "intrinsics" else DEFAULT_DEBUG_DIR)
    if args.dist is None:
        args.dist = []
    if args.images is None:
        args.images = []
    return args


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Fixed-size 9x6, 25mm chessboard PnP calibration. "
            "By default the board can be placed anywhere and the result is "
            "chessboard -> camera. Provide a known base_link -> chessboard pose "
            "only when robot base_link -> camera extrinsics are required."
        )
    )
    parser.add_argument(
        "--mode",
        choices=("extrinsics", "intrinsics"),
        default="extrinsics",
        help="Run chessboard PnP extrinsic calibration or camera intrinsic calibration.",
    )
    parser.add_argument(
        "--camera-profile",
        choices=sorted(CAMERA_PROFILES.keys()),
        default="down_orbbec",
        help=f"Known camera topic/QoS profile. Available: {profile_names_text()}",
    )
    parser.add_argument("--list-camera-profiles", action="store_true", help="Print built-in camera profiles and exit.")
    parser.add_argument("--image-topic", default=None, help="ROS Image topic override.")
    parser.add_argument("--camera-info-topic", default=None, help="ROS CameraInfo topic override.")
    parser.add_argument(
        "--camera-qos",
        choices=("sensor_data", "reliable", "system_default"),
        default=None,
        help="ROS subscription QoS. HP60C usually needs reliable; most depth/RGB cameras use sensor_data.",
    )
    parser.add_argument("--camera-name", default=None, help="Camera name written to intrinsic YAML.")
    parser.add_argument(
        "--images",
        nargs="*",
        default=[],
        help="Offline image files, directories, or shell globs. When set, ROS capture is not used.",
    )
    parser.add_argument("--intrinsics-yaml", default="", help="Camera intrinsic YAML used by extrinsics mode.")
    parser.add_argument("--fx", type=float, default=None, help="Manual focal length fx for extrinsics mode.")
    parser.add_argument("--fy", type=float, default=None, help="Manual focal length fy for extrinsics mode.")
    parser.add_argument("--cx", type=float, default=None, help="Manual principal point cx for extrinsics mode.")
    parser.add_argument("--cy", type=float, default=None, help="Manual principal point cy for extrinsics mode.")
    parser.add_argument(
        "--dist",
        nargs="*",
        type=float,
        default=[],
        help="Manual distortion coefficients for extrinsics mode.",
    )
    parser.add_argument("--cols", type=int, default=FIXED_BOARD_COLS, help="Chessboard inner-corner columns.")
    parser.add_argument("--rows", type=int, default=FIXED_BOARD_ROWS, help="Chessboard inner-corner rows.")
    parser.add_argument("--square-size-m", type=float, default=FIXED_SQUARE_SIZE_M, help="Chessboard square size in meters.")
    parser.add_argument(
        "--corner-order",
        choices=("opencv", "rotate180", "flip_x", "flip_cols", "flip_y", "flip_rows"),
        default=FIXED_CORNER_ORDER,
        help="Mapping from OpenCV detected corner order to the script board frame.",
    )
    parser.add_argument("--detector", choices=("auto", "sb", "legacy"), default=FIXED_DETECTOR)
    parser.add_argument("--frames", type=int, default=FIXED_FRAMES, help="Number of ROS frames to capture.")
    parser.add_argument("--sample-period-sec", type=float, default=FIXED_SAMPLE_PERIOD_SEC)
    parser.add_argument("--wait-sec", type=float, default=FIXED_WAIT_SEC)
    parser.add_argument("--min-board-area-px", type=float, default=FIXED_MIN_BOARD_AREA_PX)
    parser.add_argument(
        "--min-board-area-ratio",
        type=float,
        default=FIXED_MIN_BOARD_AREA_RATIO,
        help="Reject samples whose detected chessboard area ratio is below this value. 0 disables this gate.",
    )
    parser.add_argument(
        "--min-corner-margin-px",
        type=float,
        default=FIXED_MIN_CORNER_MARGIN_PX,
        help="Reject samples with any detected corner closer than this many pixels to the image edge. 0 disables this gate.",
    )
    parser.add_argument(
        "--min-sharpness-laplacian",
        type=float,
        default=FIXED_MIN_SHARPNESS_LAPLACIAN,
        help="Reject blurry samples by Laplacian variance inside the board bounding box. 0 disables this gate.",
    )
    parser.add_argument("--max-pnp-rms-px", type=float, default=FIXED_MAX_PNP_RMS_PX)
    parser.add_argument(
        "--max-final-rms-px",
        type=float,
        default=FIXED_MAX_FINAL_RMS_PX,
        help="After global refinement, drop pose inliers above this final reprojection RMS and refine again. 0 disables this pass.",
    )
    parser.add_argument(
        "--camera-on-board-side",
        choices=("positive", "negative", "any"),
        default=FIXED_CAMERA_ON_BOARD_SIDE,
        help="Expected camera side relative to chessboard +z for planar PnP mirror-solution rejection.",
    )
    parser.add_argument("--min-samples", type=int, default=FIXED_MIN_SAMPLES, help="Minimum accepted samples for extrinsics mode.")
    parser.add_argument("--pose-outlier-m", type=float, default=FIXED_POSE_OUTLIER_M)
    parser.add_argument("--pose-outlier-deg", type=float, default=FIXED_POSE_OUTLIER_DEG)
    parser.add_argument("--global-refine", choices=("auto", "on", "off"), default=FIXED_GLOBAL_REFINE)
    parser.add_argument("--refine-loss", default=FIXED_REFINE_LOSS)
    parser.add_argument("--loss-scale-px", type=float, default=FIXED_LOSS_SCALE_PX)
    parser.add_argument("--max-refine-iterations", type=int, default=FIXED_MAX_REFINE_ITERATIONS)
    parser.add_argument(
        "--distortion-model",
        choices=("plumb_bob", "rational_polynomial", "equidistant"),
        default="plumb_bob",
        help="Intrinsic calibration distortion model. equidistant uses OpenCV fisheye calibration.",
    )
    parser.add_argument(
        "--intrinsics-min-samples",
        type=int,
        default=10,
        help="Minimum accepted chessboard views for intrinsic calibration.",
    )
    parser.add_argument(
        "--base-to-board-xyz",
        nargs=3,
        type=float,
        default=None,
        help=(
            "Board origin in base_link, meters. When set, the script also writes "
            "base_link -> camera extrinsics."
        ),
    )
    parser.add_argument(
        "--base-to-board-rpy",
        nargs=3,
        type=float,
        default=[0.0, 0.0, 0.0],
        help="Board RPY in base_link, radians. Used only with --base-to-board-xyz.",
    )
    parser.add_argument(
        "--base-board-corner",
        nargs=4,
        action="append",
        default=[],
        metavar=("INDEX", "X", "Y", "Z"),
        help=(
            "Measured inner chessboard corner in base_link. INDEX is the script/debug corner index "
            "0..cols*rows-1; X/Y/Z are meters. Repeat at least 3 non-collinear corners to solve "
            "base_link -> chessboard from physical measurements."
        ),
    )
    parser.add_argument(
        "--base-board-corners-yaml",
        default="",
        help=(
            "YAML with base_board_corners: [{index: 0, xyz_m: [x,y,z]}, ...]. "
            "Equivalent to repeated --base-board-corner."
        ),
    )
    parser.add_argument(
        "--use-default-base-board-pose",
        action="store_true",
        help=(
            "Use a rough legacy 41 robot board pose. Disabled for formal calibration unless "
            "--allow-rough-default-base-board-pose is also set."
        ),
    )
    parser.add_argument("--allow-rough-default-base-board-pose", action="store_true")
    parser.add_argument("--output-yaml", default=None)
    parser.add_argument("--debug-dir", default=None)
    parser.add_argument("--no-debug-images", action="store_true")
    parser.add_argument("--self-test", action="store_true", help="Run a synthetic transform-direction self-test and exit.")
    return parser


def run_extrinsics_calibration(args: argparse.Namespace, parser: argparse.ArgumentParser) -> int:
    intrinsics = intrinsics_from_args(args)
    if args.images and intrinsics is None:
        raise RuntimeError("Offline extrinsics mode needs --intrinsics-yaml or --fx/--fy/--cx/--cy")
    board_points = build_board_points(args.cols, args.rows, args.square_size_m)

    try:
        reference_to_board, reference_to_board_source, reference_frame = resolve_reference_to_board(args, board_points)
    except ValueError as exc:
        parser.error(str(exc))

    samples = load_image_samples(args, reference_to_board)
    if samples:
        assert intrinsics is not None
    else:
        samples, intrinsics = collect_ros_samples(args, intrinsics, reference_to_board)

    assert intrinsics is not None
    print("[INFO] Calibration input", flush=True)
    print(f"  samples={len(samples)}", flush=True)
    print(f"  camera_profile={args.camera_profile}", flush=True)
    print(f"  image_topic={args.image_topic}, camera_info_topic={args.camera_info_topic}, qos={args.camera_qos}", flush=True)
    print(f"  board={args.cols}x{args.rows}, square={args.square_size_m:.6f} m", flush=True)
    print(f"  corner_order={args.corner_order}, detector={args.detector}", flush=True)
    print(f"  camera_on_board_side={args.camera_on_board_side}", flush=True)
    print(f"  calibration_mode={'free_board' if reference_frame == 'chessboard' else 'known_base_to_board'}", flush=True)
    print(f"  reference_frame={reference_frame}", flush=True)
    print(f"  reference_to_board_source={reference_to_board_source}", flush=True)
    print(f"  reference_to_board_xyz={format_vec(reference_to_board[:3, 3])}", flush=True)
    measurement_info = getattr(args, "reference_to_board_measurement", {})
    if measurement_info:
        print(f"  reference_to_board_measurement_method={measurement_info.get('method', '-')}", flush=True)
        if "rms_m" in measurement_info:
            print(
                "  reference_to_board_measurement_residual="
                f"rms={float(measurement_info['rms_m']):.6f}m "
                f"max={float(measurement_info['max_m']):.6f}m",
                flush=True,
            )
    if reference_frame == "chessboard":
        print("  base_link_extrinsic=unavailable_without_known_base_to_board_pose", flush=True)
    print("  board_definition=origin_at_center, fixed_9x6_inner_corners, square_0.025m", flush=True)
    print(
        "  intrinsics="
        f"fx={intrinsics.camera_matrix[0,0]:.3f}, fy={intrinsics.camera_matrix[1,1]:.3f}, "
        f"cx={intrinsics.camera_matrix[0,2]:.3f}, cy={intrinsics.camera_matrix[1,2]:.3f}",
        flush=True,
    )

    results: List[PnpResult] = []
    for sample in samples:
        item = process_sample(sample, board_points, intrinsics, args)
        results.append(item)
        status = "OK" if item.accepted else "REJECT"
        print(
            f"[{status}] {sample.name}: reason={item.reason}, "
            f"detector={item.detector or '-'}, area={item.board_area_px:.1f}px2, "
            f"area_ratio={item.board_area_ratio:.4f}, sharpness={item.sharpness_laplacian_var:.1f}, "
            f"pnp_rms={item.pnp_rms_px:.4f}px",
            flush=True,
        )

    accepted = [item for item in results if item.accepted]
    if len(accepted) < int(args.min_samples):
        raise RuntimeError(f"Only {len(accepted)} accepted samples; need at least {int(args.min_samples)}")

    initial_pose, inliers = robust_pose_average(results, args)
    mark_pose_filter_reasons(results, inliers)
    refined_pose, refine_info = global_refine_pose(initial_pose, inliers, board_points, intrinsics, args)
    for item in results:
        if item.accepted:
            item.final_rms_px = final_rms_for_result(item, board_points, refined_pose, intrinsics)
    filtered_inliers, final_rms_filter_info = filter_final_rms_inliers(inliers, args)
    if len(filtered_inliers) != len(inliers):
        second_pose, second_refine_info = global_refine_pose(refined_pose, filtered_inliers, board_points, intrinsics, args)
        refined_pose = second_pose
        inliers = filtered_inliers
        refine_info["second_pass_after_final_rms_filter"] = second_refine_info
        for item in results:
            if item.accepted:
                item.final_rms_px = final_rms_for_result(item, board_points, refined_pose, intrinsics)
        mark_pose_filter_reasons(results, inliers)
    refine_info["final_rms_filter"] = final_rms_filter_info

    output_yaml = Path(args.output_yaml).expanduser().resolve()
    output_yaml.parent.mkdir(parents=True, exist_ok=True)
    result_yaml = build_result_yaml(
        results,
        inliers,
        refined_pose,
        reference_to_board,
        reference_to_board_source,
        reference_frame,
        board_points,
        intrinsics,
        args,
        refine_info,
    )
    with output_yaml.open("w", encoding="utf-8") as handle:
        yaml.safe_dump(result_yaml, handle, allow_unicode=True, sort_keys=False)

    samples_by_name = {sample.name: sample for sample in samples}
    write_debug_images(results, samples_by_name, board_points, refined_pose, intrinsics, args)
    print_summary(output_yaml, results, inliers, refined_pose, reference_frame)
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    try:
        args = apply_fixed_defaults(args)
    except ValueError as exc:
        parser.error(str(exc))

    if args.self_test:
        return run_self_test()
    if args.mode == "intrinsics":
        return run_intrinsics_calibration(args)
    return run_extrinsics_calibration(args, parser)


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("\n[INFO] Interrupted", flush=True)
        raise SystemExit(130)
