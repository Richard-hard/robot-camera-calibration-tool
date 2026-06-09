#!/usr/bin/env python3
"""
AprilTag TF-based camera extrinsic calibration helper.

This script is tuned for the current wheeltec robot setup:
- camera already publishes /camera/color/image_raw and /camera/color/camera_info
- tag id 0 from family 36h11 is visible
- the tag is mounted vertically on a front wall/glass surface
- the tag center in base_link can be measured roughly

It optionally auto-starts:
- image_proc/rectify_node
- apriltag_ros/apriltag_node

It then collects multiple /tf samples of:
- camera_color_optical_frame -> tag36h11:0
- camera_link -> camera_color_frame
- camera_color_frame -> camera_color_optical_frame

Finally it estimates:
- base_link -> camera_color_optical_frame
- base_link -> camera_link

The script can compare against an existing chessboard calibration yaml when
available and uses that as the preferred orientation selector for the vertical
tag assumption.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time
from collections import defaultdict
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

try:
    import yaml  # type: ignore
except Exception:  # pragma: no cover
    yaml = None


Vec3 = List[float]
Quat = List[float]
Mat3 = List[List[float]]
TransformSample = Tuple[Vec3, Quat]


DEFAULT_TAG_CENTER_IN_BASE = [0.95, -0.01, 0.31]
DEFAULT_TAG_PARENT = "camera_color_optical_frame"
DEFAULT_TAG_CHILD = "tag36h11:0"
DEFAULT_CAMERA_LINK = "camera_link"
DEFAULT_CAMERA_COLOR = "camera_color_frame"
DEFAULT_CAMERA_OPTICAL = "camera_color_optical_frame"
DEFAULT_IMAGE_RAW_TOPIC = "/camera/color/image_raw"
DEFAULT_IMAGE_RECT_TOPIC = "/camera/color/image_rect"
DEFAULT_CAMERA_INFO_TOPIC = "/camera/color/camera_info"
DEFAULT_TAG_SIZE_M = 0.0835
DEFAULT_SAMPLE_COUNT = 40
DEFAULT_TIMEOUT_SEC = 8.0
DEFAULT_OUTPUT_NAME = "apriltag_tf_camera_extrinsic_result.json"
DEFAULT_COMPARE_YAML = "/home/wheeltec/tools/output/chessboard_extrinsic_result.yaml"
DEFAULT_PARAMS_FILE = "/home/wheeltec/dpsk_ros2/src/apriltag_ros/cfg/tags_36h11.yaml"


def utc_now_iso() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%S%z", time.localtime())


def v_add(a: Sequence[float], b: Sequence[float]) -> Vec3:
    return [float(a[i] + b[i]) for i in range(3)]


def v_sub(a: Sequence[float], b: Sequence[float]) -> Vec3:
    return [float(a[i] - b[i]) for i in range(3)]


def v_dot(a: Sequence[float], b: Sequence[float]) -> float:
    return float(sum(a[i] * b[i] for i in range(3)))


def v_norm(a: Sequence[float]) -> float:
    return math.sqrt(v_dot(a, a))


def v_cross(a: Sequence[float], b: Sequence[float]) -> Vec3:
    return [
        float(a[1] * b[2] - a[2] * b[1]),
        float(a[2] * b[0] - a[0] * b[2]),
        float(a[0] * b[1] - a[1] * b[0]),
    ]


def q_normalize(q: Sequence[float]) -> Quat:
    n = math.sqrt(sum(x * x for x in q))
    if n <= 0.0:
        raise ValueError(f"invalid quaternion norm: {q!r}")
    return [float(x / n) for x in q]


def q_align(q: Sequence[float], ref: Sequence[float]) -> Quat:
    return list(q) if sum(q[i] * ref[i] for i in range(4)) >= 0.0 else [-float(x) for x in q]


def q_to_R(q: Sequence[float]) -> Mat3:
    x, y, z, w = q_normalize(q)
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return [
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
        [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
        [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
    ]


def R_to_q(R: Sequence[Sequence[float]]) -> Quat:
    t = R[0][0] + R[1][1] + R[2][2]
    if t > 0.0:
        s = math.sqrt(t + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2][1] - R[1][2]) / s
        y = (R[0][2] - R[2][0]) / s
        z = (R[1][0] - R[0][1]) / s
    elif R[0][0] > R[1][1] and R[0][0] > R[2][2]:
        s = math.sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2.0
        w = (R[2][1] - R[1][2]) / s
        x = 0.25 * s
        y = (R[0][1] + R[1][0]) / s
        z = (R[0][2] + R[2][0]) / s
    elif R[1][1] > R[2][2]:
        s = math.sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2.0
        w = (R[0][2] - R[2][0]) / s
        x = (R[0][1] + R[1][0]) / s
        y = 0.25 * s
        z = (R[1][2] + R[2][1]) / s
    else:
        s = math.sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2.0
        w = (R[1][0] - R[0][1]) / s
        x = (R[0][2] + R[2][0]) / s
        y = (R[1][2] + R[2][1]) / s
        z = 0.25 * s
    return q_normalize([x, y, z, w])


def rpy_to_R(roll: float, pitch: float, yaw: float) -> Mat3:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = [[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]]
    ry = [[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]]
    rz = [[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]]
    return R_mul(R_mul(rz, ry), rx)


def R_to_rpy(R: Sequence[Sequence[float]]) -> Vec3:
    sy = math.hypot(float(R[0][0]), float(R[1][0]))
    if sy > 1e-9:
        roll = math.atan2(float(R[2][1]), float(R[2][2]))
        pitch = math.atan2(float(-R[2][0]), sy)
        yaw = math.atan2(float(R[1][0]), float(R[0][0]))
    else:
        roll = math.atan2(float(-R[1][2]), float(R[1][1]))
        pitch = math.atan2(float(-R[2][0]), sy)
        yaw = 0.0
    return [float(roll), float(pitch), float(yaw)]


def R_diff_deg(R1: Sequence[Sequence[float]], R2: Sequence[Sequence[float]]) -> float:
    trace = sum(float(R1[j][i]) * float(R2[j][i]) for i in range(3) for j in range(3))
    cos_angle = max(-1.0, min(1.0, (trace - 1.0) * 0.5))
    return math.degrees(math.acos(cos_angle))


def R_mul(A: Sequence[Sequence[float]], B: Sequence[Sequence[float]]) -> Mat3:
    return [[float(sum(A[i][k] * B[k][j] for k in range(3))) for j in range(3)] for i in range(3)]


def R_vec(R: Sequence[Sequence[float]], v: Sequence[float]) -> Vec3:
    return [float(sum(R[i][k] * v[k] for k in range(3))) for i in range(3)]


def T_compose(R1: Mat3, t1: Sequence[float], R2: Mat3, t2: Sequence[float]) -> Tuple[Mat3, Vec3]:
    return R_mul(R1, R2), v_add(t1, R_vec(R1, t2))


def T_inv(R: Mat3, t: Sequence[float]) -> Tuple[Mat3, Vec3]:
    Rt = [[float(R[j][i]) for j in range(3)] for i in range(3)]
    tt = [-float(sum(Rt[i][k] * t[k] for k in range(3))) for i in range(3)]
    return Rt, tt


def q_avg(quats: Sequence[Sequence[float]]) -> Quat:
    ref = q_normalize(quats[0])
    total = [0.0, 0.0, 0.0, 0.0]
    for q in quats:
        qa = q_align(q_normalize(q), ref)
        for i in range(4):
            total[i] += qa[i]
    return q_normalize(total)


def rotation_diff_deg(q1: Sequence[float], q2: Sequence[float]) -> float:
    qa = q_normalize(q1)
    qb = q_normalize(q2)
    dot = abs(sum(qa[i] * qb[i] for i in range(4)))
    dot = max(-1.0, min(1.0, dot))
    return math.degrees(2.0 * math.acos(dot))


def angle_between_vectors_deg(a: Sequence[float], b: Sequence[float]) -> float:
    an = v_norm(a)
    bn = v_norm(b)
    if an <= 0.0 or bn <= 0.0:
        return float("nan")
    dot = max(-1.0, min(1.0, v_dot(a, b) / (an * bn)))
    return math.degrees(math.acos(dot))


def transform_node(
    parent_frame: str,
    child_frame: str,
    R: Sequence[Sequence[float]],
    t: Sequence[float],
) -> Dict[str, object]:
    return {
        "parent_frame": parent_frame,
        "child_frame": child_frame,
        "translation_m": [float(v) for v in t],
        "rpy_rad": R_to_rpy(R),
        "quaternion_xyzw": R_to_q(R),
        "matrix_4x4": [
            [float(R[0][0]), float(R[0][1]), float(R[0][2]), float(t[0])],
            [float(R[1][0]), float(R[1][1]), float(R[1][2]), float(t[1])],
            [float(R[2][0]), float(R[2][1]), float(R[2][2]), float(t[2])],
            [0.0, 0.0, 0.0, 1.0],
        ],
    }


def standard_ros_link_to_optical_transform() -> Tuple[Mat3, Vec3]:
    # T_link_optical: optical x=right -> -link_y, optical y=down -> -link_z,
    # optical z=forward -> link_x. This matches the chessboard PnP tool output.
    return (
        [
            [0.0, 0.0, 1.0],
            [-1.0, 0.0, 0.0],
            [0.0, -1.0, 0.0],
        ],
        [0.0, 0.0, 0.0],
    )


def summarize_translation(samples: Sequence[Vec3]) -> Tuple[Vec3, Vec3, float, float]:
    n = len(samples)
    mean = [sum(item[i] for item in samples) / n for i in range(3)]
    axis_std: Vec3 = []
    dists: List[float] = []
    for i in range(3):
        var = sum((item[i] - mean[i]) ** 2 for item in samples) / n
        axis_std.append(math.sqrt(var))
    for item in samples:
        dists.append(v_norm(v_sub(item, mean)))
    return mean, axis_std, sum(dists) / n, max(dists)


def format_vec(values: Sequence[float], digits: int = 6) -> str:
    return "[" + ", ".join(f"{value:.{digits}f}" for value in values) + "]"


def load_compare_calibration(path: Optional[str]) -> Optional[Dict[str, object]]:
    if not path:
        return None
    yaml_path = Path(path)
    if not yaml_path.is_file() or yaml is None:
        return None
    data = yaml.safe_load(yaml_path.read_text(encoding="utf-8")) or {}
    optical = data.get("estimated_camera_optical_in_base") or {}
    link = data.get("estimated_camera_link_in_base") or {}
    if not optical or not link:
        return None
    try:
        return {
            "path": str(yaml_path),
            "optical_translation": [float(x) for x in optical["xyz_m"]],
            "optical_quaternion": [float(x) for x in optical["quaternion_xyzw"]],
            "link_translation": [float(x) for x in link["xyz_m"]],
            "link_quaternion": [float(x) for x in link["quaternion_xyzw"]],
        }
    except Exception:
        return None


def process_running(needles: Sequence[str]) -> bool:
    result = subprocess.run(
        ["ps", "-eo", "args="],
        check=True,
        capture_output=True,
        text=True,
    )
    for line in result.stdout.splitlines():
        if all(needle in line for needle in needles):
            return True
    return False


def start_process(command: Sequence[str], title: str) -> subprocess.Popen[bytes]:
    print(f"[run] start {title}: {' '.join(command)}")
    return subprocess.Popen(
        list(command),
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
    )


def maybe_start_support_nodes(args: argparse.Namespace) -> List[subprocess.Popen[bytes]]:
    started: List[subprocess.Popen[bytes]] = []
    if args.start_rectify and not process_running(["image_proc", "rectify_node"]):
        started.append(
            start_process(
                [
                    "ros2",
                    "run",
                    "image_proc",
                    "rectify_node",
                    "--ros-args",
                    "-r",
                    f"image:={args.image_raw_topic}",
                    "-r",
                    f"camera_info:={args.camera_info_topic}",
                    "-r",
                    f"image_rect:={args.image_rect_topic}",
                ],
                "image_proc/rectify_node",
            )
        )
        time.sleep(1.0)
    if args.start_apriltag and not process_running(["apriltag_ros", "apriltag_node"]):
        started.append(
            start_process(
                [
                    "ros2",
                    "run",
                    "apriltag_ros",
                    "apriltag_node",
                    "--ros-args",
                    "-r",
                    f"image_rect:={args.image_rect_topic}",
                    "-r",
                    f"camera_info:={args.camera_info_topic}",
                    "--params-file",
                    args.apriltag_params_file,
                ],
                "apriltag_ros/apriltag_node",
            )
        )
        time.sleep(1.0)
    return started


def stop_started_processes(processes: Iterable[subprocess.Popen[bytes]]) -> None:
    for process in processes:
        try:
            os.killpg(process.pid, signal.SIGTERM)
        except Exception:
            continue


def collect_tf_samples(args: argparse.Namespace) -> Dict[Tuple[str, str], List[TransformSample]]:
    import rclpy  # type: ignore
    from rclpy.node import Node  # type: ignore
    from tf2_msgs.msg import TFMessage  # type: ignore

    target_keys = {
        (args.tag_parent_frame, args.tag_child_frame),
        (args.camera_link_frame, args.camera_color_frame),
        (args.camera_color_frame, args.camera_optical_frame),
    }

    class Collector(Node):
        def __init__(self) -> None:
            super().__init__("apriltag_tf_camera_extrinsic_collector")
            self.samples: Dict[Tuple[str, str], List[TransformSample]] = defaultdict(list)
            self.create_subscription(TFMessage, "/tf", self.callback, 50)

        def callback(self, msg: TFMessage) -> None:
            for tr in msg.transforms:
                key = (tr.header.frame_id, tr.child_frame_id)
                if key not in target_keys:
                    continue
                t = [
                    float(tr.transform.translation.x),
                    float(tr.transform.translation.y),
                    float(tr.transform.translation.z),
                ]
                q = [
                    float(tr.transform.rotation.x),
                    float(tr.transform.rotation.y),
                    float(tr.transform.rotation.z),
                    float(tr.transform.rotation.w),
                ]
                self.samples[key].append((t, q))

    rclpy.init(args=None)
    node = Collector()
    try:
        start_time = time.monotonic()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            tag_count = len(node.samples[(args.tag_parent_frame, args.tag_child_frame)])
            link_count = len(node.samples[(args.camera_link_frame, args.camera_color_frame)])
            optical_count = len(node.samples[(args.camera_color_frame, args.camera_optical_frame)])
            if tag_count >= args.sample_count and link_count >= 1 and optical_count >= 1:
                break
            if time.monotonic() - start_time >= args.timeout_sec:
                break
        return dict(node.samples)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def summarize_transform_samples(samples: Sequence[TransformSample]) -> Dict[str, object]:
    translations = [item[0] for item in samples]
    quaternions = [item[1] for item in samples]
    mean_t, axis_std, mean_dist, max_dist = summarize_translation(translations)
    mean_q = q_avg(quaternions)
    return {
        "sample_count": len(samples),
        "translation_mean": mean_t,
        "translation_axis_std": axis_std,
        "translation_mean_distance": mean_dist,
        "translation_max_distance": max_dist,
        "quaternion_mean": mean_q,
    }


def enumerate_vertical_tag_orientations(
    explicit_x: Optional[str],
    explicit_y: Optional[str],
    explicit_rpy: Optional[Sequence[float]] = None,
) -> List[Dict[str, object]]:
    axes = {
        "+x": [1.0, 0.0, 0.0],
        "-x": [-1.0, 0.0, 0.0],
        "+y": [0.0, 1.0, 0.0],
        "-y": [0.0, -1.0, 0.0],
        "+z": [0.0, 0.0, 1.0],
        "-z": [0.0, 0.0, -1.0],
    }

    def build(x_name: str, y_name: str) -> Optional[Dict[str, object]]:
        x_axis = axes[x_name]
        y_axis = axes[y_name]
        if abs(v_dot(x_axis, y_axis)) > 1e-9:
            return None
        z_axis = v_cross(x_axis, y_axis)
        if abs(abs(z_axis[0]) - 1.0) > 1e-9 or abs(z_axis[1]) > 1e-9 or abs(z_axis[2]) > 1e-9:
            return None
        return {
            "x_name": x_name,
            "y_name": y_name,
            "z_axis": z_axis,
            "R_base_tag": [
                [x_axis[0], y_axis[0], z_axis[0]],
                [x_axis[1], y_axis[1], z_axis[1]],
                [x_axis[2], y_axis[2], z_axis[2]],
            ],
        }

    if explicit_rpy is not None:
        R_base_tag = rpy_to_R(float(explicit_rpy[0]), float(explicit_rpy[1]), float(explicit_rpy[2]))
        return [
            {
                "x_name": "explicit_rpy",
                "y_name": "explicit_rpy",
                "z_axis": [float(R_base_tag[i][2]) for i in range(3)],
                "R_base_tag": R_base_tag,
                "rpy_rad": [float(v) for v in explicit_rpy],
            }
        ]

    if explicit_x and explicit_y:
        candidate = build(explicit_x, explicit_y)
        if candidate is None:
            raise ValueError(
                f"invalid explicit tag axes: x={explicit_x!r}, y={explicit_y!r}; "
                "they must be orthogonal and form a wall-normal z axis parallel to +/-base_link x"
            )
        return [candidate]

    candidates: List[Dict[str, object]] = []
    for x_name in ["+y", "-y", "+z", "-z"]:
        for y_name in ["+y", "-y", "+z", "-z"]:
            candidate = build(x_name, y_name)
            if candidate is not None:
                candidates.append(candidate)
    return candidates


def score_candidate_without_compare(t_base_opt: Sequence[float], q_base_opt: Sequence[float]) -> float:
    R = q_to_R(q_base_opt)
    optical_forward = [R[0][2], R[1][2], R[2][2]]
    score = 0.0
    if t_base_opt[0] > 0.0:
        score += 3.0
    else:
        score -= 5.0
    if 0.05 < t_base_opt[2] < 1.8:
        score += 3.0
    else:
        score -= 5.0
    score -= 2.0 * abs(t_base_opt[1])
    if optical_forward[0] > 0.2:
        score += 4.0
    else:
        score -= 4.0
    if optical_forward[2] < -0.1:
        score += 4.0
    else:
        score -= 4.0
    return score


def estimate_extrinsics(args: argparse.Namespace, samples: Dict[Tuple[str, str], List[TransformSample]]) -> Dict[str, object]:
    tag_key = (args.tag_parent_frame, args.tag_child_frame)
    link_key = (args.camera_link_frame, args.camera_color_frame)
    optical_key = (args.camera_color_frame, args.camera_optical_frame)
    if tag_key not in samples or not samples[tag_key]:
        raise RuntimeError(
            f"did not receive enough TF samples for {args.tag_parent_frame} -> {args.tag_child_frame}. "
            "Check camera/image_rect/apriltag node state."
        )
    if link_key not in samples or not samples[link_key]:
        raise RuntimeError(f"missing TF samples for {args.camera_link_frame} -> {args.camera_color_frame}")
    if optical_key not in samples or not samples[optical_key]:
        raise RuntimeError(f"missing TF samples for {args.camera_color_frame} -> {args.camera_optical_frame}")

    tag_summary = summarize_transform_samples(samples[tag_key])
    link_color_summary = summarize_transform_samples(samples[link_key])
    color_optical_summary = summarize_transform_samples(samples[optical_key])

    if args.link_optical_source == "tf":
        R_link_color = q_to_R(link_color_summary["quaternion_mean"])  # type: ignore[arg-type]
        R_color_optical = q_to_R(color_optical_summary["quaternion_mean"])  # type: ignore[arg-type]
        R_link_optical, t_link_optical = T_compose(
            R_link_color,
            link_color_summary["translation_mean"],  # type: ignore[arg-type]
            R_color_optical,
            color_optical_summary["translation_mean"],  # type: ignore[arg-type]
        )
        link_optical_source = "tf_camera_link_to_color_to_optical"
    else:
        R_link_optical, t_link_optical = standard_ros_link_to_optical_transform()
        link_optical_source = "standard_ros_zero_translation"
    q_link_optical = R_to_q(R_link_optical)

    R_optical_tag = q_to_R(tag_summary["quaternion_mean"])  # type: ignore[arg-type]
    R_tag_optical, t_tag_optical = T_inv(R_optical_tag, tag_summary["translation_mean"])  # type: ignore[arg-type]
    R_optical_link, t_optical_link = T_inv(R_link_optical, t_link_optical)

    compare = load_compare_calibration(args.compare_calibration_yaml)
    candidates = []
    for orientation in enumerate_vertical_tag_orientations(args.tag_x_in_base, args.tag_y_in_base, args.tag_rpy_in_base):
        R_base_tag = orientation["R_base_tag"]  # type: ignore[assignment]
        R_base_optical, t_base_optical = T_compose(
            R_base_tag, args.tag_center_in_base, R_tag_optical, t_tag_optical
        )
        q_base_optical = R_to_q(R_base_optical)
        R_base_link, t_base_link = T_compose(R_base_optical, t_base_optical, R_optical_link, t_optical_link)
        q_base_link = R_to_q(R_base_link)

        candidate: Dict[str, object] = {
            "x_tag_in_base": orientation["x_name"],
            "y_tag_in_base": orientation["y_name"],
            "z_tag_in_base": orientation["z_axis"],
            "tag_rpy_in_base": R_to_rpy(R_base_tag),  # type: ignore[arg-type]
            "R_base_tag_matrix_3x3": R_base_tag,
            "base_to_camera_optical_translation": t_base_optical,
            "base_to_camera_optical_quaternion": q_base_optical,
            "base_to_camera_optical_rpy_rad": R_to_rpy(R_base_optical),
            "base_to_camera_link_translation": t_base_link,
            "base_to_camera_link_quaternion": q_base_link,
            "base_to_camera_link_rpy_rad": R_to_rpy(R_base_link),
        }

        if compare:
            opt_trans_err = v_norm(v_sub(t_base_optical, compare["optical_translation"]))  # type: ignore[arg-type]
            opt_rot_err = rotation_diff_deg(q_base_optical, compare["optical_quaternion"])  # type: ignore[arg-type]
            link_trans_err = v_norm(v_sub(t_base_link, compare["link_translation"]))  # type: ignore[arg-type]
            link_rot_err = rotation_diff_deg(q_base_link, compare["link_quaternion"])  # type: ignore[arg-type]
            candidate["compare_optical_translation_error_m"] = opt_trans_err
            candidate["compare_optical_rotation_error_deg"] = opt_rot_err
            candidate["compare_link_translation_error_m"] = link_trans_err
            candidate["compare_link_rotation_error_deg"] = link_rot_err
            candidate["score"] = opt_trans_err + link_trans_err + 0.01 * (opt_rot_err + link_rot_err)
        else:
            candidate["score"] = -score_candidate_without_compare(t_base_optical, q_base_optical)
        candidates.append(candidate)

    best = min(candidates, key=lambda item: float(item["score"]))

    diagnostics: Dict[str, object] = {}
    if compare:
        R_base_opt_compare = q_to_R(compare["optical_quaternion"])  # type: ignore[arg-type]
        t_base_opt_compare = compare["optical_translation"]  # type: ignore[assignment]
        R_base_tag_from_compare, t_base_tag_from_compare = T_compose(
            R_base_opt_compare,
            t_base_opt_compare,  # type: ignore[arg-type]
            R_optical_tag,
            tag_summary["translation_mean"],  # type: ignore[arg-type]
        )
        best_R_base_tag = best["R_base_tag_matrix_3x3"] if "R_base_tag_matrix_3x3" in best else None
        orientation_error_deg = (
            R_diff_deg(best_R_base_tag, R_base_tag_from_compare)  # type: ignore[arg-type]
            if best_R_base_tag is not None
            else None
        )
        supplied_center_delta = v_sub(args.tag_center_in_base, t_base_tag_from_compare)
        diagnostics["tag_pose_inferred_from_compare_calibration"] = transform_node(
            args.base_frame,
            args.tag_child_frame,
            R_base_tag_from_compare,
            t_base_tag_from_compare,
        )
        diagnostics["tag_center_delta_supplied_minus_inferred_m"] = supplied_center_delta
        diagnostics["tag_center_delta_norm_m"] = v_norm(supplied_center_delta)
        diagnostics["tag_orientation_error_vs_inferred_deg"] = orientation_error_deg
        diagnostics["tag_normal_angle_to_negative_base_x_deg"] = angle_between_vectors_deg(
            [R_base_tag_from_compare[i][2] for i in range(3)],
            [-1.0, 0.0, 0.0],
        )

    result = {
        "created_iso8601": utc_now_iso(),
        "script": str(Path(__file__).resolve()),
        "tag_center_in_base": list(args.tag_center_in_base),
        "tag_rpy_in_base": list(args.tag_rpy_in_base) if args.tag_rpy_in_base is not None else None,
        "compare_calibration_yaml": compare["path"] if compare else "",
        "tag_tf_mean": {
            "parent_frame": args.tag_parent_frame,
            "child_frame": args.tag_child_frame,
            "sample_count": tag_summary["sample_count"],
            "translation_m": tag_summary["translation_mean"],
            "translation_axis_std_m": tag_summary["translation_axis_std"],
            "mean_distance_to_mean_m": tag_summary["translation_mean_distance"],
            "max_distance_to_mean_m": tag_summary["translation_max_distance"],
            "quaternion_xyzw": tag_summary["quaternion_mean"],
        },
        "camera_link_to_camera_optical": {
            "parent_frame": args.camera_link_frame,
            "child_frame": args.camera_optical_frame,
            "source": link_optical_source,
            "translation_m": t_link_optical,
            "rpy_rad": R_to_rpy(R_link_optical),
            "quaternion_xyzw": q_link_optical,
        },
        "chosen_vertical_tag_orientation": {
            "x_tag_in_base": best["x_tag_in_base"],
            "y_tag_in_base": best["y_tag_in_base"],
            "z_tag_in_base": best["z_tag_in_base"],
            "tag_rpy_in_base": best.get("tag_rpy_in_base"),
        },
        "estimated_camera_optical_in_base": {
            "parent_frame": args.base_frame,
            "child_frame": args.camera_optical_frame,
            "translation_m": best["base_to_camera_optical_translation"],
            "rpy_rad": best["base_to_camera_optical_rpy_rad"],
            "quaternion_xyzw": best["base_to_camera_optical_quaternion"],
        },
        "estimated_camera_link_in_base": {
            "parent_frame": args.base_frame,
            "child_frame": args.camera_link_frame,
            "translation_m": best["base_to_camera_link_translation"],
            "rpy_rad": best["base_to_camera_link_rpy_rad"],
            "quaternion_xyzw": best["base_to_camera_link_quaternion"],
        },
        "diagnostics": diagnostics,
        "candidate_count": len(candidates),
        "candidates": candidates,
    }
    if compare:
        result["compare_vs_existing_calibration"] = {
            "path": compare["path"],
            "optical_translation_error_m": best["compare_optical_translation_error_m"],
            "optical_rotation_error_deg": best["compare_optical_rotation_error_deg"],
            "link_translation_error_m": best["compare_link_translation_error_m"],
            "link_rotation_error_deg": best["compare_link_rotation_error_deg"],
        }
    return result


def static_tf_command(parent: str, child: str, translation: Sequence[float], quaternion: Sequence[float]) -> str:
    return (
        "ros2 run tf2_ros static_transform_publisher "
        f"--x {translation[0]:.9f} --y {translation[1]:.9f} --z {translation[2]:.9f} "
        f"--qx {quaternion[0]:.9f} --qy {quaternion[1]:.9f} --qz {quaternion[2]:.9f} --qw {quaternion[3]:.9f} "
        f"--frame-id {parent} --child-frame-id {child}"
    )


def print_summary(result: Dict[str, object]) -> None:
    tag_tf = result["tag_tf_mean"]  # type: ignore[assignment]
    chosen = result["chosen_vertical_tag_orientation"]  # type: ignore[assignment]
    optical = result["estimated_camera_optical_in_base"]  # type: ignore[assignment]
    link = result["estimated_camera_link_in_base"]  # type: ignore[assignment]

    print()
    print("=== AprilTag TF Calibration Summary ===")
    print(
        "tag mean "
        f"{tag_tf['parent_frame']} -> {tag_tf['child_frame']} "
        f"translation={format_vec(tag_tf['translation_m'])} "
        f"quat={format_vec(tag_tf['quaternion_xyzw'])}"
    )
    print(
        "tag jitter "
        f"axis_std={format_vec(tag_tf['translation_axis_std_m'], digits=9)} "
        f"max_dist={float(tag_tf['max_distance_to_mean_m']):.9f} m"
    )
    print(
        "chosen tag orientation "
        f"x={chosen['x_tag_in_base']} y={chosen['y_tag_in_base']} z={format_vec(chosen['z_tag_in_base'])}"
    )
    print(
        "camera_color_optical_frame in base_link "
        f"translation={format_vec(optical['translation_m'])} "
        f"rpy={format_vec(optical['rpy_rad'])} "
        f"quat={format_vec(optical['quaternion_xyzw'])}"
    )
    print(
        "camera_link in base_link "
        f"translation={format_vec(link['translation_m'])} "
        f"rpy={format_vec(link['rpy_rad'])} "
        f"quat={format_vec(link['quaternion_xyzw'])}"
    )

    compare = result.get("compare_vs_existing_calibration")
    if compare:
        optical_trans = float(compare["optical_translation_error_m"])
        optical_rot = float(compare["optical_rotation_error_deg"])
        link_trans = float(compare["link_translation_error_m"])
        link_rot = float(compare["link_rotation_error_deg"])
        print(
            "compare vs existing calibration "
            f"optical_trans_err={optical_trans:.6f} m "
            f"optical_rot_err={optical_rot:.6f} deg "
            f"link_trans_err={link_trans:.6f} m "
            f"link_rot_err={link_rot:.6f} deg"
        )
        thresholds = result.get("compare_thresholds") or {}
        max_trans = float(thresholds.get("max_translation_error_m", 0.0)) if isinstance(thresholds, dict) else 0.0
        max_rot = float(thresholds.get("max_rotation_error_deg", 0.0)) if isinstance(thresholds, dict) else 0.0
        if (max_trans > 0.0 and max(optical_trans, link_trans) > max_trans) or (
            max_rot > 0.0 and max(optical_rot, link_rot) > max_rot
        ):
            print(
                "WARNING: AprilTag result differs from compare calibration beyond thresholds; "
                "do not use it as a final extrinsic until tag center/orientation is verified."
            )

    diagnostics = result.get("diagnostics") or {}
    if isinstance(diagnostics, dict) and diagnostics.get("tag_pose_inferred_from_compare_calibration"):
        inferred = diagnostics["tag_pose_inferred_from_compare_calibration"]  # type: ignore[index]
        print(
            "diagnostic inferred tag pose from compare calibration "
            f"translation={format_vec(inferred['translation_m'])} "
            f"rpy={format_vec(inferred['rpy_rad'])}"
        )
        print(
            "diagnostic tag input error "
            f"center_delta={format_vec(diagnostics['tag_center_delta_supplied_minus_inferred_m'])} "
            f"center_delta_norm={float(diagnostics['tag_center_delta_norm_m']):.6f} m "
            f"orientation_error={float(diagnostics['tag_orientation_error_vs_inferred_deg']):.6f} deg"
        )

    print()
    print("static TF commands:")
    print(
        static_tf_command(
            optical["parent_frame"],
            optical["child_frame"],
            optical["translation_m"],
            optical["quaternion_xyzw"],
        )
    )
    print(
        static_tf_command(
            link["parent_frame"],
            link["child_frame"],
            link["translation_m"],
            link["quaternion_xyzw"],
        )
    )
    print()
    print("camera position in base_link:")
    print(
        f"camera_link xyz = {format_vec(link['translation_m'], digits=9)} m"
    )
    print(
        f"camera_link rpy = {format_vec(link['rpy_rad'], digits=9)} rad"
    )
    print(
        f"camera_color_optical_frame xyz = {format_vec(optical['translation_m'], digits=9)} m"
    )
    print(
        f"camera_color_optical_frame rpy = {format_vec(optical['rpy_rad'], digits=9)} rad"
    )


def write_output(args: argparse.Namespace, result: Dict[str, object]) -> Path:
    output_path = Path(args.output_path).expanduser().resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return output_path


def run_self_test() -> int:
    R_id = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    t_id = [0.0, 0.0, 0.0]
    R_back, t_back = T_inv(*T_inv(R_id, t_id))
    assert R_back == R_id
    assert t_back == t_id

    q = [0.028239716, 0.369616718, 0.004256539, 0.928745327]
    q_roundtrip = R_to_q(q_to_R(q))
    assert rotation_diff_deg(q, q_roundtrip) < 1e-6

    tag_center = DEFAULT_TAG_CENTER_IN_BASE
    co_tag_t = [0.041911984, 0.005929185, 1.148027162]
    co_tag_q = [-0.640545918, 0.673328049, 0.262608686, 0.259551428]
    cl_co_t = [-0.00098391, 0.010013801, 0.000299467]
    cl_co_q = [0.499799192, -0.499670056, 0.504120456, -0.496380065]
    R_base_tag = [[0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]]
    R_tag_optical, t_tag_optical = T_inv(q_to_R(co_tag_q), co_tag_t)
    R_optical_link, t_optical_link = T_inv(*standard_ros_link_to_optical_transform())
    R_base_optical, t_base_optical = T_compose(R_base_tag, tag_center, R_tag_optical, t_tag_optical)
    R_base_link, t_base_link = T_compose(R_base_optical, t_base_optical, R_optical_link, t_optical_link)
    assert abs(t_base_link[0] - 0.119611936) < 1e-3
    assert abs(t_base_link[1] - 0.007357802) < 1e-3
    assert abs(t_base_link[2] - 1.103670274) < 1e-3
    R_tf_link, t_tf_link = T_inv(q_to_R(cl_co_q), cl_co_t)
    _R_base_link_tf, t_base_link_tf = T_compose(R_base_optical, t_base_optical, R_tf_link, t_tf_link)
    assert abs(t_base_link_tf[0] - 0.119991428) < 1e-3
    assert abs(t_base_link_tf[1] + 0.002596579) < 1e-3
    assert abs(t_base_link_tf[2] - 1.102221050) < 1e-3
    print("self-test passed")
    return 0


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    script_dir = Path(__file__).resolve().parent
    default_output = script_dir / "output" / DEFAULT_OUTPUT_NAME
    parser = argparse.ArgumentParser(description="AprilTag TF-based camera extrinsic calibration helper")
    parser.add_argument("--self-test", action="store_true", help="run built-in math self-test and exit")
    parser.add_argument("--base-frame", default="base_link")
    parser.add_argument("--camera-link-frame", default=DEFAULT_CAMERA_LINK)
    parser.add_argument("--camera-color-frame", default=DEFAULT_CAMERA_COLOR)
    parser.add_argument("--camera-optical-frame", default=DEFAULT_CAMERA_OPTICAL)
    parser.add_argument("--tag-parent-frame", default=DEFAULT_TAG_PARENT)
    parser.add_argument("--tag-child-frame", default=DEFAULT_TAG_CHILD)
    parser.add_argument(
        "--tag-center-in-base",
        nargs=3,
        type=float,
        metavar=("X", "Y", "Z"),
        default=list(DEFAULT_TAG_CENTER_IN_BASE),
    )
    parser.add_argument(
        "--tag-x-in-base",
        choices=["+x", "-x", "+y", "-y", "+z", "-z"],
        default="",
        help="explicit tag +x axis in base_link; default empty means auto-enumerate vertical wall candidates",
    )
    parser.add_argument(
        "--tag-y-in-base",
        choices=["+x", "-x", "+y", "-y", "+z", "-z"],
        default="",
        help="explicit tag +y axis in base_link; default empty means auto-enumerate vertical wall candidates",
    )
    parser.add_argument(
        "--tag-rpy-in-base",
        nargs=3,
        type=float,
        metavar=("ROLL", "PITCH", "YAW"),
        default=None,
        help="explicit base_link -> tag RPY in radians; overrides --tag-x-in-base/--tag-y-in-base and vertical candidate enumeration",
    )
    parser.add_argument("--sample-count", type=int, default=DEFAULT_SAMPLE_COUNT)
    parser.add_argument("--timeout-sec", type=float, default=DEFAULT_TIMEOUT_SEC)
    parser.add_argument("--image-raw-topic", default=DEFAULT_IMAGE_RAW_TOPIC)
    parser.add_argument("--image-rect-topic", default=DEFAULT_IMAGE_RECT_TOPIC)
    parser.add_argument("--camera-info-topic", default=DEFAULT_CAMERA_INFO_TOPIC)
    parser.add_argument("--apriltag-params-file", default=DEFAULT_PARAMS_FILE)
    parser.add_argument("--compare-calibration-yaml", default=DEFAULT_COMPARE_YAML)
    parser.add_argument(
        "--link-optical-source",
        choices=("standard", "tf"),
        default="standard",
        help="camera_link -> optical source. standard matches the chessboard PnP YAML convention; tf uses live camera_link->camera_color_frame->optical TF including driver offsets.",
    )
    parser.add_argument("--max-compare-translation-error-m", type=float, default=0.05)
    parser.add_argument("--max-compare-rotation-error-deg", type=float, default=2.0)
    parser.add_argument(
        "--fail-on-large-compare-error",
        action="store_true",
        help="return exit code 3 when compare calibration error exceeds thresholds",
    )
    parser.add_argument("--output-path", default=str(default_output))
    parser.add_argument("--start-rectify", action="store_true", default=True)
    parser.add_argument("--start-apriltag", action="store_true", default=True)
    parser.add_argument("--no-start-rectify", action="store_false", dest="start_rectify")
    parser.add_argument("--no-start-apriltag", action="store_false", dest="start_apriltag")
    parser.add_argument(
        "--keep-started-processes",
        action="store_true",
        help="keep auto-started rectify/apriltag processes alive after the script exits",
    )
    return parser.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = parse_args(argv)
    if args.self_test:
        return run_self_test()

    args.tag_center_in_base = [float(x) for x in args.tag_center_in_base]
    if args.tag_rpy_in_base is not None:
        args.tag_rpy_in_base = [float(x) for x in args.tag_rpy_in_base]
    args.tag_x_in_base = args.tag_x_in_base or None
    args.tag_y_in_base = args.tag_y_in_base or None
    if args.tag_rpy_in_base is not None and (args.tag_x_in_base or args.tag_y_in_base):
        print("--tag-rpy-in-base cannot be combined with --tag-x-in-base/--tag-y-in-base", file=sys.stderr)
        return 2

    if not shutil_which("ros2"):
        print("ros2 command not found; source ROS environment first", file=sys.stderr)
        return 2

    started: List[subprocess.Popen[bytes]] = []
    try:
        started = maybe_start_support_nodes(args)
        samples = collect_tf_samples(args)
        result = estimate_extrinsics(args, samples)
        result["compare_thresholds"] = {
            "max_translation_error_m": float(args.max_compare_translation_error_m),
            "max_rotation_error_deg": float(args.max_compare_rotation_error_deg),
        }
        output_path = write_output(args, result)
        print_summary(result)
        print(f"result written to: {output_path}")
        compare = result.get("compare_vs_existing_calibration") or {}
        if args.fail_on_large_compare_error and isinstance(compare, dict):
            max_trans = max(
                float(compare.get("optical_translation_error_m", 0.0)),
                float(compare.get("link_translation_error_m", 0.0)),
            )
            max_rot = max(
                float(compare.get("optical_rotation_error_deg", 0.0)),
                float(compare.get("link_rotation_error_deg", 0.0)),
            )
            if max_trans > float(args.max_compare_translation_error_m) or max_rot > float(args.max_compare_rotation_error_deg):
                return 3
        return 0
    except KeyboardInterrupt:
        print("interrupted", file=sys.stderr)
        return 130
    except Exception as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    finally:
        if started and not args.keep_started_processes:
            stop_started_processes(started)


def shutil_which(binary: str) -> Optional[str]:
    for part in os.environ.get("PATH", "").split(os.pathsep):
        path = Path(part) / binary
        if path.is_file() and os.access(path, os.X_OK):
            return str(path)
    return None


if __name__ == "__main__":
    raise SystemExit(main())
