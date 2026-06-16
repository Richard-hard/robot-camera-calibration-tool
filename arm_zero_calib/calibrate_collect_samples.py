#!/usr/bin/env python3
"""Generate safe arm joint zero calibration sample poses.

The script only prints commands and writes a CSV template. It never publishes a
ROS topic by itself. Review each printed command before running it on hardware.
"""

import argparse
import csv
import sys
from pathlib import Path
from typing import List, Sequence, Tuple

from arm_zero_kinematics import (
    LEFT_COMMAND_JOINTS,
    RIGHT_COMMAND_JOINTS,
    format_joint_state_command,
)


SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_OUTPUT_DIR = SCRIPT_DIR / "output"

# Field-verified left-arm hardware-angle anchors, in radians.
LEFT_ANCHORS: List[Tuple[str, List[float]]] = [
    ("raise", [-1.57, 0.0, 1.5, 0.0]),
    ("field_a", [-1.6755, 0.8029, 0.8727, 0.4538]),
    ("field_b", [-1.1396, 1.1177, 0.5467, 0.4795]),
]

# The right arm was not the active calibration target when this tool was split
# out. Keep a conservative anchor so the workflow remains symmetric.
RIGHT_ANCHORS: List[Tuple[str, List[float]]] = [
    ("raise", [1.57, 0.0, -1.5, 0.0]),
]

SINGLE_JOINT_DELTAS = [-0.3, 0.3]

LEFT_HW_LIMITS = [(-3.14, 1.57), (-0.82, 1.92), (-1.52, 1.52), (-2.26, 2.26)]
RIGHT_HW_LIMITS = [(-1.57, 3.14), (-1.92, 0.82), (-1.52, 1.52), (-2.26, 2.26)]


def _within_limits(angles: Sequence[float], limits: Sequence[Tuple[float, float]]) -> bool:
    return all(low <= float(value) <= high for value, (low, high) in zip(angles, limits))


def _close(left: Sequence[float], right: Sequence[float], tol: float = 1e-3) -> bool:
    return all(abs(float(a) - float(b)) <= tol for a, b in zip(left, right))


def _build_presets(side: str) -> List[Tuple[str, List[float]]]:
    if side == "left":
        anchors, limits = LEFT_ANCHORS, LEFT_HW_LIMITS
    else:
        anchors, limits = RIGHT_ANCHORS, RIGHT_HW_LIMITS

    presets: List[Tuple[str, List[float]]] = []
    seen: List[List[float]] = []

    def _add(label: str, angles: List[float]) -> None:
        rounded = [round(float(value), 4) for value in angles]
        if not _within_limits(rounded, limits):
            return
        if any(_close(rounded, existing) for existing in seen):
            return
        seen.append(rounded)
        presets.append((label, rounded))

    for anchor_name, anchor in anchors:
        _add(anchor_name, list(anchor))
        for joint_index in range(4):
            for delta in SINGLE_JOINT_DELTAS:
                perturbed = list(anchor)
                perturbed[joint_index] = float(anchor[joint_index]) + delta
                _add(f"{anchor_name}_j{joint_index + 1}{'+' if delta > 0 else '-'}", perturbed)
    return presets


def _command_joints(side: str) -> List[str]:
    return LEFT_COMMAND_JOINTS if side == "left" else RIGHT_COMMAND_JOINTS


def _topic(side: str) -> str:
    return "/left_arm_angle_cmd" if side == "left" else "/right_arm_angle_cmd"


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate arm joint zero calibration sample CSV")
    parser.add_argument("--side", choices=["left", "right"], default="left", help="arm side, default left")
    parser.add_argument(
        "--output",
        default=None,
        help="CSV output path, default arm_zero_calib/output/arm_zero_samples_<side>.csv",
    )
    parser.add_argument("--dry-run", action="store_true", help="print commands only; do not write CSV")
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="allow overwriting an existing CSV template",
    )
    args = parser.parse_args()

    side = args.side
    presets = _build_presets(side)
    if not presets:
        print(f"no {side} arm presets generated", file=sys.stderr)
        return 1

    topic = _topic(side)
    names = _command_joints(side)

    print(f"# Arm joint zero calibration collection ({side}), {len(presets)} poses")
    print("# Safety: commands are printed for manual review; this script does not publish topics.")
    print("# Workflow: move to a safe pose -> run one command -> wait for stability -> measure tool point in base_link -> fill CSV.")
    print("# Measurement point: use the same physical tool reference point for every row.")
    print()
    for index, (label, angles) in enumerate(presets):
        command = format_joint_state_command(topic, names, angles)
        print(f"[{index:02d}] {label}")
        print(f"     {command}")
    print()

    if args.dry_run:
        print("# dry-run: CSV not written.")
        return 0

    output_path = Path(args.output or (DEFAULT_OUTPUT_DIR / f"arm_zero_samples_{side}.csv"))
    if output_path.exists() and not args.overwrite:
        print(
            f"CSV already exists and --overwrite was not set: {output_path}\n"
            f"Use --overwrite only if existing measured values can be cleared.",
            file=sys.stderr,
        )
        return 1
    output_path.parent.mkdir(parents=True, exist_ok=True)

    with output_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["label", "hw1", "hw2", "hw3", "hw4", "measured_x", "measured_y", "measured_z", "notes"])
        for label, angles in presets:
            writer.writerow([label, *(f"{value:.6f}" for value in angles), "", "", "", ""])

    print(f"# Wrote collection template: {output_path}")
    print("# Fill measured_x/measured_y/measured_z in meters, leave unsafe or unmeasured rows blank, then run calibrate_solve_arm_zero.py.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
