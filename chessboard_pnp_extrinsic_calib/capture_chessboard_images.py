#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Capture reusable chessboard image sets from a ROS Image topic.

The calibration and validation scripts can run offline from these saved images.
Keeping capture separate makes it easier to collect independent calibration and
validation sets without changing the calibration math.
"""

from __future__ import annotations

import argparse
import datetime as _dt
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence

import cv2
import yaml

from pnp_chessboard_extrinsic_calib import (
    CAMERA_PROFILES,
    DEFAULT_DEBUG_DIR,
    FIXED_BOARD_COLS,
    FIXED_BOARD_ROWS,
    FIXED_CORNER_ORDER,
    FIXED_DETECTOR,
    FIXED_FRAMES,
    FIXED_MIN_BOARD_AREA_RATIO,
    FIXED_MIN_BOARD_AREA_PX,
    FIXED_MIN_CORNER_MARGIN_PX,
    FIXED_MIN_SHARPNESS_LAPLACIAN,
    FIXED_SAMPLE_PERIOD_SEC,
    FIXED_SQUARE_SIZE_M,
    FIXED_WAIT_SEC,
    apply_camera_profile,
    chessboard_quality_metrics,
    detect_chessboard,
    draw_corner_debug,
    get_ros_qos_profile,
    profile_names_text,
    quality_rejection_reason,
)


SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_CAPTURE_ROOT = SCRIPT_DIR / "output" / "captures"


def now_iso() -> str:
    return _dt.datetime.now().astimezone().isoformat(timespec="seconds")


def default_output_dir() -> Path:
    stamp = _dt.datetime.now().astimezone().strftime("%Y%m%d_%H%M%S")
    return DEFAULT_CAPTURE_ROOT / stamp


def safe_name(text: str) -> str:
    return "".join(ch if ch.isalnum() or ch in ("-", "_") else "_" for ch in text)


def write_manifest(path: Path, data: Dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as handle:
        yaml.safe_dump(data, handle, allow_unicode=True, sort_keys=False)


def capture_ros_images(args: argparse.Namespace) -> int:
    try:
        import rclpy
        from cv_bridge import CvBridge
        from rclpy.node import Node
        from sensor_msgs.msg import Image as ROSImage
    except Exception as exc:
        raise RuntimeError("ROS capture requires rclpy, sensor_msgs, and cv_bridge") from exc

    output_dir = Path(args.output_dir).expanduser().resolve()
    image_dir = output_dir / "images"
    rejected_dir = output_dir / "rejected"
    debug_dir = Path(args.debug_dir).expanduser().resolve() if args.debug_dir else output_dir / "debug"
    image_dir.mkdir(parents=True, exist_ok=True)
    if args.save_rejected:
        rejected_dir.mkdir(parents=True, exist_ok=True)
    if args.debug_images:
        debug_dir.mkdir(parents=True, exist_ok=True)

    qos_profile = get_ros_qos_profile(args.camera_qos)
    manifest_path = output_dir / "manifest.yaml"

    manifest: Dict[str, Any] = {
        "created_unix_time": float(time.time()),
        "created_iso8601": now_iso(),
        "method": "chessboard_ros_image_capture",
        "camera_profile": args.camera_profile,
        "camera_name": args.camera_name,
        "image_topic": args.image_topic,
        "camera_qos": args.camera_qos,
        "output_dir": str(output_dir),
        "pattern": {
            "inner_corners": [int(args.cols), int(args.rows)],
            "square_size_m": float(args.square_size_m),
            "corner_order": args.corner_order,
            "detector": args.detector,
            "min_board_area_px2": float(args.min_board_area_px),
            "min_board_area_ratio": float(args.min_board_area_ratio),
            "min_corner_margin_px": float(args.min_corner_margin_px),
            "min_sharpness_laplacian": float(args.min_sharpness_laplacian),
        },
        "capture": {
            "target_accepted_frames": int(args.frames),
            "sample_period_sec": float(args.sample_period_sec),
            "wait_sec": float(args.wait_sec),
            "require_chessboard": bool(args.require_chessboard),
            "save_rejected": bool(args.save_rejected),
        },
        "images": [],
        "rejected": [],
    }

    class CaptureNode(Node):
        def __init__(self) -> None:
            super().__init__("chessboard_image_capture")
            self.bridge = CvBridge()
            self.accepted_count = 0
            self.rejected_count = 0
            self.seen_count = 0
            self.last_capture = 0.0
            self.create_subscription(ROSImage, args.image_topic, self.image_callback, qos_profile)
            self.get_logger().info(
                f"capture image_topic={args.image_topic} qos={args.camera_qos} output_dir={output_dir}"
            )

        def image_callback(self, msg: Any) -> None:
            if self.accepted_count >= int(args.frames):
                return
            now = time.monotonic()
            if now - self.last_capture < float(args.sample_period_sec):
                return
            self.last_capture = now
            self.seen_count += 1
            image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            corners, raw, detector_name, area = detect_chessboard(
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
            accepted = True
            reason = "ok"
            if args.require_chessboard and corners is None:
                accepted = False
                reason = "chessboard_not_found"
            elif args.require_chessboard and metrics["board_area_px2"] < float(args.min_board_area_px):
                accepted = False
                reason = f"board_area_too_small:{metrics['board_area_px2']:.1f}px2"
            elif args.require_chessboard:
                quality_reason = quality_rejection_reason(probe, args)
                if quality_reason is not None:
                    accepted = False
                    reason = quality_reason

            if accepted:
                self.accepted_count += 1
                stem = f"{safe_name(args.prefix)}_{self.accepted_count:03d}"
                image_path = image_dir / f"{stem}.png"
                cv2.imwrite(str(image_path), image)
                entry = {
                    "name": stem,
                    "image_path": str(image_path),
                    "frame_id": str(getattr(msg.header, "frame_id", "")),
                    "stamp_sec": int(getattr(msg.header.stamp, "sec", 0)),
                    "stamp_nanosec": int(getattr(msg.header.stamp, "nanosec", 0)),
                    "detector": detector_name,
                    "board_area_px2": float(metrics["board_area_px2"]),
                    "board_area_ratio": float(metrics["board_area_ratio"]),
                    "min_corner_margin_px": float(metrics["min_corner_margin_px"]),
                    "sharpness_laplacian_var": float(metrics["sharpness_laplacian_var"]),
                    "quality_score": float(metrics["quality_score"]),
                    "accepted": True,
                    "reason": reason,
                }
                manifest["images"].append(entry)
                if args.debug_images:
                    draw_corner_debug(
                        image,
                        corners,
                        args.cols,
                        args.rows,
                        debug_dir / f"{stem}_corners.jpg",
                        f"{stem} {reason}",
                    )
                self.get_logger().info(
                    f"saved {self.accepted_count}/{int(args.frames)}: {image_path.name} "
                    f"area={metrics['board_area_px2']:.1f}px2 "
                    f"area_ratio={metrics['board_area_ratio']:.4f} "
                    f"sharpness={metrics['sharpness_laplacian_var']:.1f}"
                )
            else:
                self.rejected_count += 1
                stem = f"rejected_{self.rejected_count:03d}"
                entry = {
                    "name": stem,
                    "frame_id": str(getattr(msg.header, "frame_id", "")),
                    "stamp_sec": int(getattr(msg.header.stamp, "sec", 0)),
                    "stamp_nanosec": int(getattr(msg.header.stamp, "nanosec", 0)),
                    "detector": detector_name,
                    "board_area_px2": float(metrics["board_area_px2"]),
                    "board_area_ratio": float(metrics["board_area_ratio"]),
                    "min_corner_margin_px": float(metrics["min_corner_margin_px"]),
                    "sharpness_laplacian_var": float(metrics["sharpness_laplacian_var"]),
                    "quality_score": float(metrics["quality_score"]),
                    "accepted": False,
                    "reason": reason,
                }
                if args.save_rejected:
                    image_path = rejected_dir / f"{stem}.png"
                    cv2.imwrite(str(image_path), image)
                    entry["image_path"] = str(image_path)
                manifest["rejected"].append(entry)
                if args.debug_images:
                    draw_corner_debug(
                        image,
                        corners,
                        args.cols,
                        args.rows,
                        debug_dir / f"{stem}_corners.jpg",
                        f"{stem} {reason}",
                    )
                self.get_logger().info(f"rejected frame: {reason}")
            manifest["updated_unix_time"] = float(time.time())
            manifest["updated_iso8601"] = now_iso()
            write_manifest(manifest_path, manifest)

    rclpy.init(args=None)
    node = CaptureNode()
    deadline = time.monotonic() + float(args.wait_sec)
    try:
        while rclpy.ok() and time.monotonic() < deadline and node.accepted_count < int(args.frames):
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        manifest["summary"] = {
            "seen_frames": int(node.seen_count),
            "accepted_frames": int(node.accepted_count),
            "rejected_frames": int(node.rejected_count),
            "completed": bool(node.accepted_count >= int(args.frames)),
        }
        manifest["finished_unix_time"] = float(time.time())
        manifest["finished_iso8601"] = now_iso()
        write_manifest(manifest_path, manifest)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    print("\n========== Chessboard Capture Summary ==========", flush=True)
    print(f"accepted: {manifest['summary']['accepted_frames']}/{int(args.frames)}", flush=True)
    print(f"rejected: {manifest['summary']['rejected_frames']}", flush=True)
    print(f"images: {image_dir}", flush=True)
    print(f"manifest: {manifest_path}", flush=True)
    if manifest["summary"]["accepted_frames"] < int(args.frames):
        raise RuntimeError(
            f"Only captured {manifest['summary']['accepted_frames']} accepted frames before timeout; "
            f"need {int(args.frames)}"
        )
    return 0


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Capture reusable chessboard image sets from a ROS Image topic.")
    parser.add_argument(
        "--camera-profile",
        choices=sorted(CAMERA_PROFILES.keys()),
        default="down_orbbec",
        help=f"Known camera topic/QoS profile. Available: {profile_names_text()}",
    )
    parser.add_argument("--list-camera-profiles", action="store_true")
    parser.add_argument("--image-topic", default=None)
    parser.add_argument("--camera-info-topic", default=None)
    parser.add_argument("--camera-qos", choices=("sensor_data", "reliable", "system_default"), default=None)
    parser.add_argument("--camera-name", default=None)
    parser.add_argument("--output-dir", default=None)
    parser.add_argument("--debug-dir", default="")
    parser.add_argument("--debug-images", action="store_true")
    parser.add_argument("--prefix", default="chessboard")
    parser.add_argument("--frames", type=int, default=FIXED_FRAMES)
    parser.add_argument("--sample-period-sec", type=float, default=FIXED_SAMPLE_PERIOD_SEC)
    parser.add_argument("--wait-sec", type=float, default=FIXED_WAIT_SEC)
    parser.add_argument("--cols", type=int, default=FIXED_BOARD_COLS)
    parser.add_argument("--rows", type=int, default=FIXED_BOARD_ROWS)
    parser.add_argument("--square-size-m", type=float, default=FIXED_SQUARE_SIZE_M)
    parser.add_argument(
        "--corner-order",
        choices=("opencv", "rotate180", "flip_x", "flip_cols", "flip_y", "flip_rows"),
        default=FIXED_CORNER_ORDER,
    )
    parser.add_argument("--detector", choices=("auto", "sb", "legacy"), default=FIXED_DETECTOR)
    parser.add_argument("--min-board-area-px", type=float, default=FIXED_MIN_BOARD_AREA_PX)
    parser.add_argument("--min-board-area-ratio", type=float, default=FIXED_MIN_BOARD_AREA_RATIO)
    parser.add_argument("--min-corner-margin-px", type=float, default=FIXED_MIN_CORNER_MARGIN_PX)
    parser.add_argument("--min-sharpness-laplacian", type=float, default=FIXED_MIN_SHARPNESS_LAPLACIAN)
    parser.add_argument("--no-require-chessboard", dest="require_chessboard", action="store_false")
    parser.add_argument("--save-rejected", action="store_true")
    parser.set_defaults(require_chessboard=True)
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    if args.output_dir is None:
        args.output_dir = str(default_output_dir())
    try:
        args = apply_camera_profile(args)
    except ValueError as exc:
        parser.error(str(exc))
    return capture_ros_images(args)


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("\n[INFO] Interrupted", flush=True)
        raise SystemExit(130)
