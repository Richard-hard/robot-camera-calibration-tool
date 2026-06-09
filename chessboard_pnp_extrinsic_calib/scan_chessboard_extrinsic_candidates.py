#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Scan chessboard corner-order / board-pose candidates for extrinsic calibration.

This is an offline diagnostic tool. Use it when the chessboard is detected but
PnP is rejected because the board normal or corner order does not match the
current physical setup.
"""

from __future__ import annotations

import argparse
import datetime as _dt
import math
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np
import yaml

from pnp_chessboard_extrinsic_calib import (
    FIXED_BOARD_COLS,
    FIXED_BOARD_ROWS,
    FIXED_CORNER_ORDER,
    FIXED_DETECTOR,
    FIXED_MIN_BOARD_AREA_PX,
    FIXED_SQUARE_SIZE_M,
    Intrinsics,
    board_to_camera_z_m,
    build_board_points,
    detect_chessboard,
    expand_image_inputs,
    format_vec,
    invert_transform,
    load_intrinsics_yaml,
    make_transform,
    matrix_to_rpy,
    parse_pose_node,
    pnp_rms_px,
    rotation_angle_deg,
    rpy_to_matrix,
    solve_board_pose_pnp,
    transform_to_yaml_node,
    weighted_quaternion_average,
)


DEFAULT_OUTPUT = Path(__file__).resolve().parent / "output" / "candidate_scan_report.yaml"
DEFAULT_CORNER_ORDERS = ("rotate180", "flip_x", "flip_y", "opencv")
DEFAULT_BOARD_SIDES = ("positive", "negative")
DEFAULT_BOARD_RPY_CANDIDATES = (
    ("rpy_0_0_0", (0.0, 0.0, 0.0)),
    ("rpy_0_0_pos90", (0.0, 0.0, math.pi * 0.5)),
    ("rpy_0_0_neg90", (0.0, 0.0, -math.pi * 0.5)),
    ("rpy_0_pos90_0", (0.0, math.pi * 0.5, 0.0)),
    ("rpy_0_neg90_0", (0.0, -math.pi * 0.5, 0.0)),
    ("rpy_pos90_0_0", (math.pi * 0.5, 0.0, 0.0)),
    ("rpy_neg90_0_0", (-math.pi * 0.5, 0.0, 0.0)),
    ("rpy_pi_0_0", (math.pi, 0.0, 0.0)),
    ("rpy_pi_0_pos90", (math.pi, 0.0, math.pi * 0.5)),
    ("rpy_pi_0_neg90", (math.pi, 0.0, -math.pi * 0.5)),
)


def now_iso() -> str:
    return _dt.datetime.now().astimezone().isoformat(timespec="seconds")


def parse_order_list(text: str) -> List[str]:
    return [item.strip() for item in text.replace(",", " ").split() if item.strip()]


def parse_rpy_candidate(text: str) -> Tuple[str, Tuple[float, float, float]]:
    if "=" in text:
        label, values_text = text.split("=", 1)
        label = label.strip()
    else:
        label = ""
        values_text = text
    values = [float(item) for item in values_text.replace(",", " ").split() if item]
    if len(values) != 3:
        raise ValueError(f"board rpy candidate must have 3 values: {text}")
    if not label:
        label = "rpy_" + "_".join(f"{value:.4g}" for value in values)
    return label, (values[0], values[1], values[2])


def load_images(image_args: Sequence[str]) -> List[Tuple[str, Path, np.ndarray]]:
    paths = expand_image_inputs(image_args)
    if not paths:
        raise RuntimeError("No images matched --images")
    images: List[Tuple[str, Path, np.ndarray]] = []
    for path in paths:
        image = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if image is None:
            raise RuntimeError(f"failed to read image: {path}")
        images.append((path.stem, path, image))
    return images


def intrinsics_from_args(args: argparse.Namespace) -> Intrinsics:
    if args.intrinsics_yaml:
        return load_intrinsics_yaml(args.intrinsics_yaml)
    if args.fx is None or args.fy is None or args.cx is None or args.cy is None:
        raise RuntimeError("Pass --intrinsics-yaml or --fx --fy --cx --cy")
    dist = np.asarray(args.dist or [0.0, 0.0, 0.0, 0.0, 0.0], dtype=np.float64).reshape(-1)
    return Intrinsics(
        camera_matrix=np.array(
            [[float(args.fx), 0.0, float(args.cx)], [0.0, float(args.fy), float(args.cy)], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        ),
        dist_coeffs=dist,
        source="command_line",
    )


def transform_average(transforms: Sequence[np.ndarray], weights: Sequence[float]) -> np.ndarray:
    weights_arr = np.asarray(weights, dtype=np.float64).reshape(-1)
    weights_arr = weights_arr / float(np.sum(weights_arr))
    translation = np.sum(
        np.asarray([item[:3, 3] for item in transforms], dtype=np.float64) * weights_arr.reshape(-1, 1),
        axis=0,
    )
    rotation = weighted_quaternion_average([item[:3, :3] for item in transforms], weights_arr)
    return make_transform(rotation, translation)


def stats(values: Sequence[float]) -> Dict[str, Any]:
    finite = [float(v) for v in values if math.isfinite(float(v))]
    if not finite:
        return {"count": 0, "min": None, "median": None, "max": None, "mean": None, "std": None}
    arr = np.asarray(finite, dtype=np.float64)
    return {
        "count": int(arr.size),
        "min": float(np.min(arr)),
        "median": float(np.median(arr)),
        "max": float(np.max(arr)),
        "mean": float(np.mean(arr)),
        "std": float(np.std(arr)),
    }


def pose_spread(transforms: Sequence[np.ndarray], average_pose: np.ndarray) -> Dict[str, Any]:
    translation_mm = [float(np.linalg.norm(item[:3, 3] - average_pose[:3, 3]) * 1000.0) for item in transforms]
    rotation_deg = [rotation_angle_deg(average_pose[:3, :3], item[:3, :3]) for item in transforms]
    return {
        "translation_from_average_mm": stats(translation_mm),
        "rotation_from_average_deg": stats(rotation_deg),
    }


def scan_candidates(args: argparse.Namespace) -> int:
    images = load_images(args.images)
    intrinsics = intrinsics_from_args(args)
    board_points = build_board_points(args.cols, args.rows, args.square_size_m)
    reference_to_board_base = parse_pose_node(
        {"xyz_m": args.base_to_board_xyz, "rpy_rad": [0.0, 0.0, 0.0]},
        "base_to_board_xyz",
    )
    corner_orders = parse_order_list(args.corner_orders)
    board_sides = parse_order_list(args.board_sides)
    rpy_candidates = [parse_rpy_candidate(item) for item in args.board_rpy_candidate]

    report_candidates: List[Dict[str, Any]] = []
    detections_cache: Dict[str, Dict[str, Any]] = {}

    for order in corner_orders:
        detections: List[Dict[str, Any]] = []
        for name, path, image in images:
            corners, raw, detector_name, area = detect_chessboard(image, args.cols, args.rows, args.detector, order)
            detections.append(
                {
                    "name": name,
                    "path": str(path),
                    "corners": corners,
                    "detector": detector_name,
                    "area": float(area),
                }
            )
        detections_cache[order] = {
            "detected": int(sum(1 for item in detections if item["corners"] is not None)),
            "area_px2": stats([item["area"] for item in detections if item["corners"] is not None]),
        }

        for side in board_sides:
            solved: List[Dict[str, Any]] = []
            for item in detections:
                corners = item["corners"]
                if corners is None or item["area"] < float(args.min_board_area_px):
                    continue
                try:
                    camera_to_board, rms, method = solve_board_pose_pnp(board_points, corners, intrinsics, side)
                except Exception as exc:
                    solved.append(
                        {
                            "name": item["name"],
                            "accepted": False,
                            "reason": f"{type(exc).__name__}:{exc}",
                        }
                    )
                    continue
                solved.append(
                    {
                        "name": item["name"],
                        "accepted": True,
                        "camera_to_board": camera_to_board,
                        "pnp_rms_px": float(rms),
                        "pnp_method": method,
                        "board_to_camera_z_m": board_to_camera_z_m(camera_to_board),
                    }
                )

            accepted = [item for item in solved if item.get("accepted")]
            for label, rpy in rpy_candidates:
                reference_to_board = make_transform(rpy_to_matrix(*rpy), args.base_to_board_xyz)
                transforms = [reference_to_board @ invert_transform(item["camera_to_board"]) for item in accepted]
                weights = [1.0 / max(float(item["pnp_rms_px"]) ** 2, 1e-6) for item in accepted]
                if transforms:
                    average_pose = transform_average(transforms, weights)
                    spread = pose_spread(transforms, average_pose)
                    camera_xyz = [float(v) for v in average_pose[:3, 3]]
                    camera_rpy = [float(v) for v in matrix_to_rpy(average_pose[:3, :3])]
                    sanity = {
                        "camera_z_in_range": bool(args.camera_z_min <= average_pose[2, 3] <= args.camera_z_max),
                        "camera_distance_m": float(np.linalg.norm(average_pose[:3, 3])),
                    }
                    average_node = transform_to_yaml_node(average_pose)
                else:
                    spread = {}
                    camera_xyz = []
                    camera_rpy = []
                    sanity = {}
                    average_node = None

                report_candidates.append(
                    {
                        "corner_order": order,
                        "camera_on_board_side": side,
                        "board_rpy_label": label,
                        "base_to_board_xyz": [float(v) for v in args.base_to_board_xyz],
                        "base_to_board_rpy": [float(v) for v in rpy],
                        "accepted_samples": int(len(accepted)),
                        "total_images": int(len(images)),
                        "pnp_rms_px": stats([item["pnp_rms_px"] for item in accepted]),
                        "board_to_camera_z_m": stats([item["board_to_camera_z_m"] for item in accepted]),
                        "estimated_camera_optical_in_base": average_node,
                        "estimated_camera_xyz_m": camera_xyz,
                        "estimated_camera_rpy_rad": camera_rpy,
                        "pose_spread": spread,
                        "sanity": sanity,
                    }
                )

    def rank_key(item: Dict[str, Any]) -> Tuple[Any, ...]:
        rms = item["pnp_rms_px"].get("median")
        spread = item.get("pose_spread", {}).get("translation_from_average_mm", {}).get("max")
        camera_ok = item.get("sanity", {}).get("camera_z_in_range", False)
        return (
            -int(item["accepted_samples"]),
            0 if camera_ok else 1,
            float("inf") if rms is None else float(rms),
            float("inf") if spread is None else float(spread),
        )

    report_candidates.sort(key=rank_key)
    report = {
        "created_unix_time": float(time.time()),
        "created_iso8601": now_iso(),
        "method": "chessboard_extrinsic_candidate_scan",
        "images": [str(path) for _name, path, _image in images],
        "intrinsics": {
            "source": intrinsics.source,
            "camera_matrix": [[float(v) for v in row] for row in intrinsics.camera_matrix],
            "dist_coeffs": [float(v) for v in intrinsics.dist_coeffs.reshape(-1)],
        },
        "pattern": {
            "inner_corners": [int(args.cols), int(args.rows)],
            "square_size_m": float(args.square_size_m),
        },
        "detections_by_corner_order": detections_cache,
        "candidates": report_candidates,
    }
    output_yaml = Path(args.output_yaml).expanduser().resolve()
    output_yaml.parent.mkdir(parents=True, exist_ok=True)
    with output_yaml.open("w", encoding="utf-8") as handle:
        yaml.safe_dump(report, handle, allow_unicode=True, sort_keys=False)

    print("\n========== Candidate Scan Summary ==========", flush=True)
    for idx, item in enumerate(report_candidates[: int(args.print_top)], 1):
        rms = item["pnp_rms_px"].get("median")
        spread_max = item.get("pose_spread", {}).get("translation_from_average_mm", {}).get("max")
        print(
            f"{idx:02d} order={item['corner_order']} side={item['camera_on_board_side']} "
            f"board_rpy={item['board_rpy_label']} accepted={item['accepted_samples']}/{item['total_images']} "
            f"median_rms_px={rms} spread_max_mm={spread_max} "
            f"camera_xyz={format_vec(item['estimated_camera_xyz_m']) if item['estimated_camera_xyz_m'] else '[]'} "
            f"camera_rpy={format_vec(item['estimated_camera_rpy_rad'], 9) if item['estimated_camera_rpy_rad'] else '[]'}",
            flush=True,
        )
    print(f"wrote: {output_yaml}", flush=True)
    return 0


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Scan chessboard extrinsic candidate settings from offline images.")
    parser.add_argument("--images", nargs="+", required=True)
    parser.add_argument("--output-yaml", default=str(DEFAULT_OUTPUT))
    parser.add_argument("--intrinsics-yaml", default="")
    parser.add_argument("--fx", type=float, default=None)
    parser.add_argument("--fy", type=float, default=None)
    parser.add_argument("--cx", type=float, default=None)
    parser.add_argument("--cy", type=float, default=None)
    parser.add_argument("--dist", nargs="*", type=float, default=[])
    parser.add_argument("--base-to-board-xyz", nargs=3, type=float, default=[0.66, 0.0, 0.69])
    parser.add_argument(
        "--board-rpy-candidate",
        action="append",
        default=[f"{label}={' '.join(str(v) for v in values)}" for label, values in DEFAULT_BOARD_RPY_CANDIDATES],
        help="Candidate as label=roll pitch yaw. Can be passed multiple times.",
    )
    parser.add_argument("--corner-orders", default=" ".join(DEFAULT_CORNER_ORDERS))
    parser.add_argument("--board-sides", default=" ".join(DEFAULT_BOARD_SIDES))
    parser.add_argument("--cols", type=int, default=FIXED_BOARD_COLS)
    parser.add_argument("--rows", type=int, default=FIXED_BOARD_ROWS)
    parser.add_argument("--square-size-m", type=float, default=FIXED_SQUARE_SIZE_M)
    parser.add_argument("--detector", choices=("auto", "sb", "legacy"), default=FIXED_DETECTOR)
    parser.add_argument("--min-board-area-px", type=float, default=FIXED_MIN_BOARD_AREA_PX)
    parser.add_argument("--camera-z-min", type=float, default=0.2)
    parser.add_argument("--camera-z-max", type=float, default=2.0)
    parser.add_argument("--print-top", type=int, default=12)
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    return scan_candidates(args)


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("\n[INFO] Interrupted", flush=True)
        raise SystemExit(130)
