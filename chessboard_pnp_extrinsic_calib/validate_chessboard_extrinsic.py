#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Independent validation utilities for chessboard camera extrinsics.

This script intentionally lives outside the calibration script so calibration
and acceptance checks can evolve separately.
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
    FIXED_CAMERA_ON_BOARD_SIDE,
    FIXED_CORNER_ORDER,
    FIXED_DETECTOR,
    FIXED_MIN_BOARD_AREA_PX,
    FIXED_SQUARE_SIZE_M,
    Intrinsics,
    board_to_camera_z_m,
    build_board_points,
    chessboard_quality_metrics,
    detect_chessboard,
    draw_corner_debug,
    draw_projection_debug,
    expand_image_inputs,
    invert_transform,
    load_intrinsics_yaml,
    matrix_to_quat_xyzw,
    matrix_to_rpy,
    parse_pose_node,
    project_camera_points,
    rotation_angle_deg,
    solve_board_pose_pnp,
    transform_points,
    transform_to_yaml_node,
    weighted_quaternion_average,
)


DEFAULT_REPORT = Path(__file__).resolve().parent / "output" / "extrinsic_validation_report.yaml"
DEFAULT_DEBUG_DIR = Path(__file__).resolve().parent / "output" / "validation_debug"


def now_iso() -> str:
    return _dt.datetime.now().astimezone().isoformat(timespec="seconds")


def finite_or_none(value: float) -> Optional[float]:
    return None if not math.isfinite(float(value)) else float(value)


def safe_name(text: str) -> str:
    return "".join(ch if ch.isalnum() or ch in ("-", "_") else "_" for ch in text)


def yaml_matrix_data(node: Any) -> List[float]:
    if isinstance(node, dict) and "data" in node:
        return [float(v) for v in node["data"]]
    if isinstance(node, list):
        arr = np.asarray(node, dtype=np.float64)
        return [float(v) for v in arr.reshape(-1)]
    raise ValueError("matrix node must be a list or a mapping with data")


def intrinsics_from_yaml_data(data: Dict[str, Any], source: str) -> Optional[Intrinsics]:
    node = data.get("camera_intrinsics")
    if isinstance(node, dict):
        matrix_node = node.get("camera_matrix")
        if matrix_node is not None:
            matrix = np.asarray(yaml_matrix_data(matrix_node), dtype=np.float64).reshape(3, 3)
            dist = node.get("dist_coeffs", node.get("distortion_coefficients", []))
            dist_coeffs = np.asarray(yaml_matrix_data(dist) if isinstance(dist, dict) else dist, dtype=np.float64).reshape(-1)
            if dist_coeffs.size == 0:
                dist_coeffs = np.zeros((5,), dtype=np.float64)
            return Intrinsics(
                camera_matrix=matrix,
                dist_coeffs=dist_coeffs,
                image_width=node.get("image_width"),
                image_height=node.get("image_height"),
                source=f"{source}:camera_intrinsics",
            )
    if "camera_matrix" in data:
        matrix = np.asarray(yaml_matrix_data(data["camera_matrix"]), dtype=np.float64).reshape(3, 3)
        dist_node = data.get("distortion_coefficients", data.get("D", []))
        dist_coeffs = np.asarray(
            yaml_matrix_data(dist_node) if isinstance(dist_node, dict) else dist_node,
            dtype=np.float64,
        ).reshape(-1)
        if dist_coeffs.size == 0:
            dist_coeffs = np.zeros((5,), dtype=np.float64)
        return Intrinsics(
            camera_matrix=matrix,
            dist_coeffs=dist_coeffs,
            image_width=data.get("image_width"),
            image_height=data.get("image_height"),
            source=source,
        )
    return None


def load_yaml(path: str) -> Dict[str, Any]:
    yaml_path = Path(path).expanduser().resolve()
    with yaml_path.open("r", encoding="utf-8") as handle:
        return yaml.safe_load(handle) or {}


def load_validation_intrinsics(args: argparse.Namespace, extrinsics_data: Dict[str, Any]) -> Intrinsics:
    if args.intrinsics_yaml:
        return load_intrinsics_yaml(args.intrinsics_yaml)
    intr = intrinsics_from_yaml_data(extrinsics_data, args.extrinsics_yaml)
    if intr is None:
        raise RuntimeError("No intrinsics found. Pass --intrinsics-yaml or use an extrinsics YAML containing camera_intrinsics.")
    return intr


def load_board_poses(path_text: str) -> Dict[str, np.ndarray]:
    if not path_text:
        return {}
    path = Path(path_text).expanduser().resolve()
    data = load_yaml(str(path))
    if not isinstance(data, dict):
        raise ValueError("--board-poses-yaml must contain a mapping")
    root = data.get("board_poses", data.get("reference_to_board_by_image", data))
    if not isinstance(root, dict):
        raise ValueError("--board-poses-yaml board_poses/reference_to_board_by_image must be a mapping")
    poses: Dict[str, np.ndarray] = {}
    for key, node in root.items():
        poses[str(key)] = parse_pose_node(node, f"board_pose:{key}")
    return poses


def choose_reference_to_camera(data: Dict[str, Any], key: str) -> Tuple[np.ndarray, str]:
    if key != "auto":
        if key not in data:
            raise KeyError(f"Transform key not found in extrinsics YAML: {key}")
        return parse_pose_node(data[key], key), key
    for candidate in (
        "estimated_camera_optical_in_reference",
        "estimated_camera_optical_in_base",
        "estimated_camera_optical_in_chessboard",
    ):
        if candidate in data:
            return parse_pose_node(data[candidate], candidate), candidate
    raise KeyError("No estimated camera optical transform found in extrinsics YAML")


def choose_reference_to_board(data: Dict[str, Any], key: str) -> Tuple[np.ndarray, str]:
    if key != "auto":
        if key not in data:
            raise KeyError(f"Board transform key not found in extrinsics YAML: {key}")
        return parse_pose_node(data[key], key), key
    for candidate in ("reference_to_board", "assumed_base_to_board", "base_to_board"):
        if candidate in data:
            return parse_pose_node(data[candidate], candidate), candidate
    return np.eye(4, dtype=np.float64), "identity_fallback"


def board_pose_for_image(name: str, path: Path, default_pose: np.ndarray, board_poses: Dict[str, np.ndarray]) -> Tuple[np.ndarray, str]:
    for key in (name, path.name, str(path)):
        if key in board_poses:
            return board_poses[key], key
    return default_pose, "default"


def load_images(image_args: Sequence[str]) -> List[Tuple[str, Path, np.ndarray]]:
    paths = expand_image_inputs(image_args)
    if not paths:
        raise RuntimeError("No validation images matched --images")
    images: List[Tuple[str, Path, np.ndarray]] = []
    for path in paths:
        if not path.exists():
            raise FileNotFoundError(f"image not found: {path}")
        image = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if image is None:
            raise RuntimeError(f"failed to read image: {path}")
        images.append((path.stem, path, image))
    return images


def transform_average(transforms: Sequence[np.ndarray], weights: Optional[np.ndarray] = None) -> np.ndarray:
    if not transforms:
        raise ValueError("No transforms to average")
    if weights is None:
        weights = np.ones((len(transforms),), dtype=np.float64)
    weights = np.asarray(weights, dtype=np.float64).reshape(-1)
    weights = weights / float(np.sum(weights))
    translation = np.sum(
        np.asarray([item[:3, 3] for item in transforms], dtype=np.float64) * weights.reshape(-1, 1),
        axis=0,
    )
    rotation = weighted_quaternion_average([item[:3, :3] for item in transforms], weights)
    result = np.eye(4, dtype=np.float64)
    result[:3, :3] = rotation
    result[:3, 3] = translation
    return result


def transform_error(a: np.ndarray, b: np.ndarray) -> Tuple[float, float]:
    translation_mm = float(np.linalg.norm(a[:3, 3] - b[:3, 3]) * 1000.0)
    rotation_deg = rotation_angle_deg(a[:3, :3], b[:3, :3])
    return translation_mm, rotation_deg


def percentile(values: Sequence[float], q: float) -> Optional[float]:
    finite = [float(v) for v in values if math.isfinite(float(v))]
    if not finite:
        return None
    return float(np.percentile(np.asarray(finite, dtype=np.float64), q))


def stats_node(values: Sequence[float]) -> Dict[str, Any]:
    finite = [float(v) for v in values if math.isfinite(float(v))]
    if not finite:
        return {"count": 0, "min": None, "median": None, "p95": None, "max": None, "mean": None, "std": None}
    arr = np.asarray(finite, dtype=np.float64)
    return {
        "count": int(arr.size),
        "min": float(np.min(arr)),
        "median": float(np.median(arr)),
        "p95": float(np.percentile(arr, 95.0)),
        "max": float(np.max(arr)),
        "mean": float(np.mean(arr)),
        "std": float(np.std(arr)),
    }


def make_check(name: str, value: Optional[float], op: str, threshold: float, unit: str) -> Dict[str, Any]:
    if value is None:
        passed = False
    elif op == "<=":
        passed = float(value) <= float(threshold)
    elif op == ">=":
        passed = float(value) >= float(threshold)
    else:
        raise ValueError(f"unsupported check op: {op}")
    return {
        "name": name,
        "value": value,
        "op": op,
        "threshold": float(threshold),
        "unit": unit,
        "passed": bool(passed),
    }


def project_from_reference_pose(
    board_points: np.ndarray,
    reference_to_board: np.ndarray,
    reference_to_camera: np.ndarray,
    intrinsics: Intrinsics,
) -> np.ndarray:
    points_reference = transform_points(reference_to_board, board_points)
    points_camera = transform_points(invert_transform(reference_to_camera), points_reference)
    return project_camera_points(points_camera, intrinsics)


def image_coverage(corners_uv: np.ndarray, width: int, height: int) -> Dict[str, float]:
    corners = np.asarray(corners_uv, dtype=np.float64).reshape(-1, 2)
    area = float(cv2.contourArea(cv2.convexHull(corners.astype(np.float32))))
    center = np.mean(corners, axis=0)
    return {
        "board_area_px2": area,
        "image_area_px2": float(width * height),
        "board_area_ratio": area / float(width * height),
        "center_u_norm": float(center[0] / max(float(width), 1.0)),
        "center_v_norm": float(center[1] / max(float(height), 1.0)),
    }


def validate_single(args: argparse.Namespace) -> int:
    extrinsics_path = Path(args.extrinsics_yaml).expanduser().resolve()
    data = load_yaml(str(extrinsics_path))
    intrinsics = load_validation_intrinsics(args, data)
    reference_to_camera, camera_key = choose_reference_to_camera(data, args.transform_key)
    reference_to_board, board_key = choose_reference_to_board(data, args.board_transform_key)
    board_poses = load_board_poses(args.board_poses_yaml)
    board_points = build_board_points(args.cols, args.rows, args.square_size_m)

    images = load_images(args.images)
    detector_args = argparse.Namespace(
        cols=args.cols,
        rows=args.rows,
        detector=args.detector,
        corner_order=args.corner_order,
        min_board_area_px=args.min_board_area_px,
        camera_on_board_side=args.camera_on_board_side,
        max_pnp_rms_px=float("inf"),
    )

    debug_dir = Path(args.debug_dir).expanduser().resolve()
    if args.debug_images:
        debug_dir.mkdir(parents=True, exist_ok=True)

    samples: List[Dict[str, Any]] = []
    solved_poses: List[np.ndarray] = []
    solved_weights: List[float] = []
    reprojection_rms_values: List[float] = []
    pose_translation_errors_mm: List[float] = []
    pose_rotation_errors_deg: List[float] = []
    coverage_ratios: List[float] = []
    center_u_values: List[float] = []
    center_v_values: List[float] = []
    margin_values: List[float] = []
    sharpness_values: List[float] = []
    quality_score_values: List[float] = []

    for name, path, image in images:
        image_reference_to_board, image_board_pose_key = board_pose_for_image(name, path, reference_to_board, board_poses)
        corners, raw, detector_name, area = detect_chessboard(image, args.cols, args.rows, args.detector, args.corner_order)
        metrics = chessboard_quality_metrics(image, corners, area)
        node: Dict[str, Any] = {
            "name": name,
            "image_path": str(path),
            "accepted": False,
            "reason": "not_processed",
            "detector": detector_name,
            "board_area_px2": float(metrics["board_area_px2"]),
            "board_area_ratio": float(metrics["board_area_ratio"]),
            "min_corner_margin_px": float(metrics["min_corner_margin_px"]),
            "sharpness_laplacian_var": float(metrics["sharpness_laplacian_var"]),
            "quality_score": float(metrics["quality_score"]),
            "board_pose_key": image_board_pose_key,
        }
        if corners is None:
            node["reason"] = "chessboard_not_found"
            samples.append(node)
            if args.debug_images:
                draw_corner_debug(image, None, args.cols, args.rows, debug_dir / f"{safe_name(name)}_corners.jpg", node["reason"])
            continue
        if metrics["board_area_px2"] < float(args.min_board_area_px):
            node["reason"] = f"board_area_too_small:{metrics['board_area_px2']:.1f}px2"
            samples.append(node)
            if args.debug_images:
                draw_corner_debug(image, corners, args.cols, args.rows, debug_dir / f"{safe_name(name)}_corners.jpg", node["reason"])
            continue

        projected = project_from_reference_pose(board_points, image_reference_to_board, reference_to_camera, intrinsics)
        delta = projected - corners.reshape(-1, 2)
        reprojection_rms = float(np.sqrt(np.mean(np.sum(delta * delta, axis=1))))
        reprojection_max = float(np.max(np.linalg.norm(delta, axis=1)))

        try:
            camera_to_board, pnp_rms, pnp_method = solve_board_pose_pnp(
                board_points,
                corners,
                intrinsics,
                args.camera_on_board_side,
            )
            solved_reference_to_camera = image_reference_to_board @ invert_transform(camera_to_board)
            translation_error_mm, rotation_error_deg = transform_error(solved_reference_to_camera, reference_to_camera)
            board_camera_z = board_to_camera_z_m(camera_to_board)
            node["accepted"] = True
            node["reason"] = "ok"
            node["pnp_method"] = pnp_method
            node["pnp_rms_px"] = float(pnp_rms)
            node["board_to_camera_z_m"] = float(board_camera_z)
            node["pose_vs_yaml_translation_error_mm"] = float(translation_error_mm)
            node["pose_vs_yaml_rotation_error_deg"] = float(rotation_error_deg)
            solved_poses.append(solved_reference_to_camera)
            solved_weights.append(1.0 / max(float(pnp_rms) ** 2, 1e-6))
            pose_translation_errors_mm.append(translation_error_mm)
            pose_rotation_errors_deg.append(rotation_error_deg)
        except Exception as exc:
            node["accepted"] = False
            node["reason"] = f"pnp_failed:{type(exc).__name__}:{exc}"
            pnp_rms = float("nan")

        height, width = image.shape[:2]
        coverage = image_coverage(corners, width, height)
        coverage_ratios.append(coverage["board_area_ratio"])
        center_u_values.append(coverage["center_u_norm"])
        center_v_values.append(coverage["center_v_norm"])
        margin_values.append(float(metrics["min_corner_margin_px"]))
        sharpness_values.append(float(metrics["sharpness_laplacian_var"]))
        quality_score_values.append(float(metrics["quality_score"]))
        reprojection_rms_values.append(reprojection_rms)
        node.update(coverage)
        node["reprojection_rms_px"] = reprojection_rms
        node["reprojection_max_error_px"] = reprojection_max
        samples.append(node)

        if args.debug_images:
            draw_corner_debug(
                image,
                corners,
                args.cols,
                args.rows,
                debug_dir / f"{safe_name(name)}_corners.jpg",
                f"{name} {node['reason']}",
            )
            draw_projection_debug(
                image,
                corners,
                projected,
                args.cols,
                args.rows,
                debug_dir / f"{safe_name(name)}_projection.jpg",
                f"{name} reprojection={reprojection_rms:.3f}px",
            )

    accepted_count = len(solved_poses)
    pose_stats: Dict[str, Any] = {"available": bool(accepted_count)}
    if accepted_count:
        weights = np.asarray(solved_weights, dtype=np.float64)
        weights /= float(np.sum(weights))
        average_pose = transform_average(solved_poses, weights)
        avg_translation_mm, avg_rotation_deg = transform_error(average_pose, reference_to_camera)
        pose_stats.update(
            {
                "average_pose_in_reference": transform_to_yaml_node(average_pose),
                "average_pose_vs_yaml_translation_error_mm": float(avg_translation_mm),
                "average_pose_vs_yaml_rotation_error_deg": float(avg_rotation_deg),
                "per_frame_vs_yaml_translation_error_mm": stats_node(pose_translation_errors_mm),
                "per_frame_vs_yaml_rotation_error_deg": stats_node(pose_rotation_errors_deg),
            }
        )

        if accepted_count >= 3:
            loo_translation: List[float] = []
            loo_rotation: List[float] = []
            for idx, heldout in enumerate(solved_poses):
                train = [pose for pose_idx, pose in enumerate(solved_poses) if pose_idx != idx]
                train_weights = np.asarray(
                    [weight for weight_idx, weight in enumerate(solved_weights) if weight_idx != idx],
                    dtype=np.float64,
                )
                loo_pose = transform_average(train, train_weights)
                t_mm, r_deg = transform_error(loo_pose, heldout)
                loo_translation.append(t_mm)
                loo_rotation.append(r_deg)
            pose_stats["leave_one_out_translation_error_mm"] = stats_node(loo_translation)
            pose_stats["leave_one_out_rotation_error_deg"] = stats_node(loo_rotation)

        if accepted_count >= 3 and args.bootstrap_samples > 0:
            rng = np.random.default_rng(int(args.bootstrap_seed))
            bootstrap_poses: List[np.ndarray] = []
            for _ in range(int(args.bootstrap_samples)):
                indices = rng.integers(0, accepted_count, size=accepted_count)
                boot = [solved_poses[int(index)] for index in indices]
                boot_weights = np.asarray([solved_weights[int(index)] for index in indices], dtype=np.float64)
                bootstrap_poses.append(transform_average(boot, boot_weights))
            translations = np.asarray([pose[:3, 3] for pose in bootstrap_poses], dtype=np.float64)
            rotations = [pose[:3, :3] for pose in bootstrap_poses]
            mean_boot = transform_average(bootstrap_poses)
            rotation_spread = [rotation_angle_deg(mean_boot[:3, :3], rot) for rot in rotations]
            pose_stats["bootstrap"] = {
                "samples": int(args.bootstrap_samples),
                "translation_std_mm_xyz": [float(v) for v in (np.std(translations, axis=0) * 1000.0)],
                "translation_norm_std_mm": float(np.std(np.linalg.norm(translations - np.mean(translations, axis=0), axis=1)) * 1000.0),
                "rotation_spread_deg": stats_node(rotation_spread),
            }

        if accepted_count >= 4:
            half = accepted_count // 2
            first_pose = transform_average(solved_poses[:half])
            second_pose = transform_average(solved_poses[half:])
            split_t_mm, split_r_deg = transform_error(first_pose, second_pose)
            pose_stats["first_half_vs_second_half"] = {
                "translation_error_mm": float(split_t_mm),
                "rotation_error_deg": float(split_r_deg),
            }

    quality = {
        "total_images": int(len(images)),
        "accepted_images": int(accepted_count),
        "reprojection_rms_px": stats_node(reprojection_rms_values),
        "coverage": {
            "board_area_ratio": stats_node(coverage_ratios),
            "center_u_norm": stats_node(center_u_values),
            "center_v_norm": stats_node(center_v_values),
        },
        "image_quality": {
            "corner_margin_px": stats_node(margin_values),
            "sharpness_laplacian_var": stats_node(sharpness_values),
            "quality_score": stats_node(quality_score_values),
        },
        "pose_consistency": pose_stats,
    }

    checks = [
        make_check("accepted_images", float(accepted_count), ">=", float(args.min_accepted), "images"),
        make_check(
            "median_reprojection_rms_px",
            quality["reprojection_rms_px"]["median"],
            "<=",
            float(args.max_median_reprojection_rms_px),
            "px",
        ),
        make_check(
            "p95_reprojection_rms_px",
            quality["reprojection_rms_px"]["p95"],
            "<=",
            float(args.max_p95_reprojection_rms_px),
            "px",
        ),
        make_check(
            "median_pose_translation_error_mm",
            pose_stats.get("per_frame_vs_yaml_translation_error_mm", {}).get("median"),
            "<=",
            float(args.max_median_translation_error_mm),
            "mm",
        ),
        make_check(
            "p95_pose_translation_error_mm",
            pose_stats.get("per_frame_vs_yaml_translation_error_mm", {}).get("p95"),
            "<=",
            float(args.max_p95_translation_error_mm),
            "mm",
        ),
        make_check(
            "median_pose_rotation_error_deg",
            pose_stats.get("per_frame_vs_yaml_rotation_error_deg", {}).get("median"),
            "<=",
            float(args.max_median_rotation_error_deg),
            "deg",
        ),
        make_check(
            "p95_pose_rotation_error_deg",
            pose_stats.get("per_frame_vs_yaml_rotation_error_deg", {}).get("p95"),
            "<=",
            float(args.max_p95_rotation_error_deg),
            "deg",
        ),
        make_check(
            "median_board_area_ratio",
            quality["coverage"]["board_area_ratio"]["median"],
            ">=",
            float(args.min_median_board_area_ratio),
            "ratio",
        ),
    ]

    bootstrap = pose_stats.get("bootstrap", {})
    if bootstrap:
        checks.append(
            make_check(
                "bootstrap_rotation_spread_p95_deg",
                bootstrap["rotation_spread_deg"]["p95"],
                "<=",
                float(args.max_bootstrap_rotation_p95_deg),
                "deg",
            )
        )
        checks.append(
            make_check(
                "bootstrap_translation_norm_std_mm",
                bootstrap["translation_norm_std_mm"],
                "<=",
                float(args.max_bootstrap_translation_std_mm),
                "mm",
            )
        )

    passed = all(bool(item["passed"]) for item in checks)
    report = {
        "created_unix_time": float(time.time()),
        "created_iso8601": now_iso(),
        "method": "chessboard_extrinsic_independent_validation",
        "status": "pass" if passed else "fail",
        "extrinsics_yaml": str(extrinsics_path),
        "camera_transform_key": camera_key,
        "board_transform_key": board_key,
        "board_poses_yaml": str(Path(args.board_poses_yaml).expanduser().resolve()) if args.board_poses_yaml else "",
        "reference_frame": data.get("reference_frame", ""),
        "camera_intrinsics": {
            "source": intrinsics.source,
            "image_width": intrinsics.image_width,
            "image_height": intrinsics.image_height,
            "camera_matrix": [[float(v) for v in row] for row in intrinsics.camera_matrix],
            "dist_coeffs": [float(v) for v in intrinsics.dist_coeffs.reshape(-1)],
        },
        "pattern": {
            "inner_corners": [int(args.cols), int(args.rows)],
            "square_size_m": float(args.square_size_m),
            "corner_order": args.corner_order,
            "expected_camera_side": args.camera_on_board_side,
        },
        "estimated_camera_optical_in_reference": transform_to_yaml_node(reference_to_camera),
        "reference_to_board": transform_to_yaml_node(reference_to_board),
        "quality": quality,
        "checks": checks,
        "per_image": samples,
    }

    output_yaml = Path(args.output_yaml).expanduser().resolve()
    output_yaml.parent.mkdir(parents=True, exist_ok=True)
    with output_yaml.open("w", encoding="utf-8") as handle:
        yaml.safe_dump(report, handle, allow_unicode=True, sort_keys=False)

    print("\n========== Extrinsic Validation Summary ==========", flush=True)
    print(f"status: {'PASS' if passed else 'FAIL'}", flush=True)
    print(f"images: accepted={accepted_count}/{len(images)}", flush=True)
    print(
        "reprojection_rms_px: "
        f"median={quality['reprojection_rms_px']['median']} p95={quality['reprojection_rms_px']['p95']} "
        f"max={quality['reprojection_rms_px']['max']}",
        flush=True,
    )
    if pose_stats.get("available"):
        print(
            "pose_vs_yaml: "
            f"translation_median_mm={pose_stats['per_frame_vs_yaml_translation_error_mm']['median']} "
            f"translation_p95_mm={pose_stats['per_frame_vs_yaml_translation_error_mm']['p95']} "
            f"rotation_median_deg={pose_stats['per_frame_vs_yaml_rotation_error_deg']['median']} "
            f"rotation_p95_deg={pose_stats['per_frame_vs_yaml_rotation_error_deg']['p95']}",
            flush=True,
        )
    failed_checks = [item for item in checks if not item["passed"]]
    if failed_checks:
        print("failed_checks:", flush=True)
        for item in failed_checks:
            print(f"  - {item['name']}: {item['value']} {item['op']} {item['threshold']} {item['unit']}", flush=True)
    print(f"wrote: {output_yaml}", flush=True)
    return 0 if passed or args.no_fail_exit_code else 2


def compare_extrinsics(args: argparse.Namespace) -> int:
    entries: List[Dict[str, Any]] = []
    for path_text in args.extrinsics_yaml:
        path = Path(path_text).expanduser().resolve()
        data = load_yaml(str(path))
        transform, key = choose_reference_to_camera(data, args.transform_key)
        entries.append(
            {
                "path": str(path),
                "reference_frame": data.get("reference_frame", ""),
                "transform_key": key,
                "transform": transform,
            }
        )

    pairs: List[Dict[str, Any]] = []
    translation_errors: List[float] = []
    rotation_errors: List[float] = []
    for i in range(len(entries)):
        for j in range(i + 1, len(entries)):
            t_mm, r_deg = transform_error(entries[i]["transform"], entries[j]["transform"])
            translation_errors.append(t_mm)
            rotation_errors.append(r_deg)
            pairs.append(
                {
                    "a": entries[i]["path"],
                    "b": entries[j]["path"],
                    "reference_frame_a": entries[i]["reference_frame"],
                    "reference_frame_b": entries[j]["reference_frame"],
                    "translation_error_mm": float(t_mm),
                    "rotation_error_deg": float(r_deg),
                    "same_reference_frame": bool(entries[i]["reference_frame"] == entries[j]["reference_frame"]),
                }
            )

    mean_pose = transform_average([entry["transform"] for entry in entries])
    per_run = []
    for entry in entries:
        t_mm, r_deg = transform_error(entry["transform"], mean_pose)
        per_run.append(
            {
                "path": entry["path"],
                "reference_frame": entry["reference_frame"],
                "transform_key": entry["transform_key"],
                "vs_mean_translation_error_mm": float(t_mm),
                "vs_mean_rotation_error_deg": float(r_deg),
                "xyz_m": [float(v) for v in entry["transform"][:3, 3]],
                "rpy_rad": [float(v) for v in matrix_to_rpy(entry["transform"][:3, :3])],
                "quaternion_xyzw": [float(v) for v in matrix_to_quat_xyzw(entry["transform"][:3, :3])],
            }
        )

    checks = [
        make_check("max_pairwise_translation_error_mm", percentile(translation_errors, 100), "<=", args.max_translation_error_mm, "mm"),
        make_check("max_pairwise_rotation_error_deg", percentile(rotation_errors, 100), "<=", args.max_rotation_error_deg, "deg"),
    ]
    same_frame = all(item["same_reference_frame"] for item in pairs)
    checks.append({"name": "same_reference_frame", "value": same_frame, "op": "==", "threshold": True, "unit": "bool", "passed": bool(same_frame)})
    passed = all(bool(item["passed"]) for item in checks)

    report = {
        "created_unix_time": float(time.time()),
        "created_iso8601": now_iso(),
        "method": "chessboard_extrinsic_run_to_run_compare",
        "status": "pass" if passed else "fail",
        "mean_camera_optical_in_reference": transform_to_yaml_node(mean_pose),
        "pairwise_translation_error_mm": stats_node(translation_errors),
        "pairwise_rotation_error_deg": stats_node(rotation_errors),
        "checks": checks,
        "per_run": per_run,
        "pairs": pairs,
    }

    output_yaml = Path(args.output_yaml).expanduser().resolve()
    output_yaml.parent.mkdir(parents=True, exist_ok=True)
    with output_yaml.open("w", encoding="utf-8") as handle:
        yaml.safe_dump(report, handle, allow_unicode=True, sort_keys=False)

    print("\n========== Extrinsic Run Compare Summary ==========", flush=True)
    print(f"status: {'PASS' if passed else 'FAIL'}", flush=True)
    print(f"runs: {len(entries)}", flush=True)
    print(
        "pairwise: "
        f"translation_max_mm={report['pairwise_translation_error_mm']['max']} "
        f"rotation_max_deg={report['pairwise_rotation_error_deg']['max']}",
        flush=True,
    )
    failed_checks = [item for item in checks if not item["passed"]]
    if failed_checks:
        print("failed_checks:", flush=True)
        for item in failed_checks:
            print(f"  - {item['name']}: {item['value']} {item['op']} {item['threshold']} {item['unit']}", flush=True)
    print(f"wrote: {output_yaml}", flush=True)
    return 0 if passed or args.no_fail_exit_code else 2


def run_self_test() -> int:
    intrinsics = Intrinsics(
        camera_matrix=np.array([[720.0, 0.0, 480.0], [0.0, 720.0, 360.0], [0.0, 0.0, 1.0]], dtype=np.float64),
        dist_coeffs=np.zeros((5,), dtype=np.float64),
        image_width=960,
        image_height=720,
        source="self_test",
    )
    board_points = build_board_points(FIXED_BOARD_COLS, FIXED_BOARD_ROWS, FIXED_SQUARE_SIZE_M)
    reference_to_board = np.eye(4, dtype=np.float64)
    reference_to_camera = np.eye(4, dtype=np.float64)
    reference_to_camera[:3, :3] = np.diag([1.0, -1.0, -1.0])
    reference_to_camera[:3, 3] = np.array([0.0, 0.0, 0.72], dtype=np.float64)

    projected = project_from_reference_pose(board_points, reference_to_board, reference_to_camera, intrinsics)
    camera_to_board, pnp_rms, _method = solve_board_pose_pnp(
        board_points,
        projected,
        intrinsics,
        FIXED_CAMERA_ON_BOARD_SIDE,
    )
    solved_reference_to_camera = reference_to_board @ invert_transform(camera_to_board)
    translation_mm, rotation_deg = transform_error(solved_reference_to_camera, reference_to_camera)
    reprojection = project_from_reference_pose(board_points, reference_to_board, reference_to_camera, intrinsics)
    reprojection_rms = float(np.sqrt(np.mean(np.sum((reprojection - projected) ** 2, axis=1))))
    print(
        "self-test "
        f"reprojection_rms={reprojection_rms:.10f}px "
        f"pnp_rms={pnp_rms:.10f}px "
        f"translation_error={translation_mm:.10f}mm "
        f"rotation_error={rotation_deg:.10f}deg",
        flush=True,
    )
    if reprojection_rms > 1e-9 or pnp_rms > 1e-7 or translation_mm > 1e-5 or rotation_deg > 1e-5:
        return 1
    return 0


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Validate chessboard PnP camera extrinsic stability and accuracy.")
    parser.add_argument("--self-test", action="store_true", help="Run synthetic geometry self-test and exit.")
    subparsers = parser.add_subparsers(dest="command")

    single = subparsers.add_parser("single", help="Validate one extrinsic YAML against an independent chessboard image set.")
    single.add_argument("--extrinsics-yaml", required=True)
    single.add_argument("--intrinsics-yaml", default="")
    single.add_argument("--images", nargs="+", required=True)
    single.add_argument("--output-yaml", default=str(DEFAULT_REPORT))
    single.add_argument("--debug-dir", default=str(DEFAULT_DEBUG_DIR))
    single.add_argument("--debug-images", action="store_true")
    single.add_argument("--no-fail-exit-code", action="store_true")
    single.add_argument("--transform-key", default="auto")
    single.add_argument("--board-transform-key", default="auto")
    single.add_argument(
        "--board-poses-yaml",
        default="",
        help=(
            "Optional per-image reference_to_board poses. Keys may be image stem, file name, or full path. "
            "Use this when validation images were captured with the board moved between frames."
        ),
    )
    single.add_argument("--cols", type=int, default=FIXED_BOARD_COLS)
    single.add_argument("--rows", type=int, default=FIXED_BOARD_ROWS)
    single.add_argument("--square-size-m", type=float, default=FIXED_SQUARE_SIZE_M)
    single.add_argument("--corner-order", default=FIXED_CORNER_ORDER, choices=("opencv", "rotate180", "flip_x", "flip_cols", "flip_y", "flip_rows"))
    single.add_argument("--detector", default=FIXED_DETECTOR, choices=("auto", "sb", "legacy"))
    single.add_argument("--camera-on-board-side", default=FIXED_CAMERA_ON_BOARD_SIDE, choices=("positive", "negative", "any"))
    single.add_argument("--min-board-area-px", type=float, default=FIXED_MIN_BOARD_AREA_PX)
    single.add_argument("--min-accepted", type=int, default=5)
    single.add_argument("--bootstrap-samples", type=int, default=200)
    single.add_argument("--bootstrap-seed", type=int, default=7)
    single.add_argument("--max-median-reprojection-rms-px", type=float, default=1.5)
    single.add_argument("--max-p95-reprojection-rms-px", type=float, default=3.0)
    single.add_argument("--max-median-translation-error-mm", type=float, default=10.0)
    single.add_argument("--max-p95-translation-error-mm", type=float, default=30.0)
    single.add_argument("--max-median-rotation-error-deg", type=float, default=1.0)
    single.add_argument("--max-p95-rotation-error-deg", type=float, default=3.0)
    single.add_argument("--max-bootstrap-translation-std-mm", type=float, default=8.0)
    single.add_argument("--max-bootstrap-rotation-p95-deg", type=float, default=1.0)
    single.add_argument("--min-median-board-area-ratio", type=float, default=0.04)
    single.set_defaults(func=validate_single)

    compare = subparsers.add_parser("compare", help="Compare multiple extrinsic YAML files from repeated calibration runs.")
    compare.add_argument("--extrinsics-yaml", nargs="+", required=True)
    compare.add_argument("--output-yaml", default=str(DEFAULT_REPORT))
    compare.add_argument("--transform-key", default="auto")
    compare.add_argument("--max-translation-error-mm", type=float, default=20.0)
    compare.add_argument("--max-rotation-error-deg", type=float, default=2.0)
    compare.add_argument("--no-fail-exit-code", action="store_true")
    compare.set_defaults(func=compare_extrinsics)
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    if args.self_test:
        return run_self_test()
    if not hasattr(args, "func"):
        parser.error("command is required unless --self-test is used")
    return int(args.func(args))


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("\n[INFO] Interrupted", flush=True)
        raise SystemExit(130)
