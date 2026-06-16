#!/usr/bin/env python3
"""Lightweight FK helpers for 4-DOF DPSK arm zero calibration.

This module is intentionally ROS-free. It parses the robot URDF directly and
implements only the small subset needed by the arm zero calibration tools.
"""

import math
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np


LEGACY_LEFT_ARM_JOINTS = [
    "left_link0_joint",
    "left_link1_joint",
    "left_link2_joint",
    "left_link3_joint",
]
LEGACY_RIGHT_ARM_JOINTS = [
    "right_link0_joint",
    "right_link1_joint",
    "right_link2_joint",
    "right_link3_joint",
]
ROS2_CONTROL_LEFT_ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4"]
ROS2_CONTROL_RIGHT_ARM_JOINTS = ["joint_5", "joint_6", "joint_7", "joint_8"]
LEFT_ARM_JOINT_CANDIDATES = [LEGACY_LEFT_ARM_JOINTS, ROS2_CONTROL_LEFT_ARM_JOINTS]
RIGHT_ARM_JOINT_CANDIDATES = [LEGACY_RIGHT_ARM_JOINTS, ROS2_CONTROL_RIGHT_ARM_JOINTS]
LEFT_BASE_JOINT = "left_base_link_joint"
RIGHT_BASE_JOINT = "right_base_link_joint"
LEFT_WRIST_LINK = "left_link3"
RIGHT_WRIST_LINK = "right_link3"

LEFT_COMMAND_JOINTS = ["joint1", "joint2", "joint3", "joint4"]
RIGHT_COMMAND_JOINTS = ["joint5", "joint6", "joint7", "joint8"]

# Hardware command signs are topic-side conventions. The calibration solves:
# urdf = sign * (hw - hardware_zero_rad).
LEFT_ARM_COMMAND_SIGNS = [1.0, 1.0, 1.0, -1.0]
RIGHT_ARM_COMMAND_SIGNS = [1.0, -1.0, -1.0, -1.0]


def hardware_to_urdf(
    side: str,
    hardware_angles: Sequence[float],
    hardware_zero_rad: Optional[Sequence[float]] = None,
) -> List[float]:
    signs = _arm_signs(side)
    zero = _resolve_hardware_zero(hardware_zero_rad)
    return [
        float(sign) * (float(hardware_angles[index]) - float(zero[index]))
        for index, sign in enumerate(signs)
    ]


def format_joint_state_command(topic: str, names: Sequence[str], positions: Sequence[float]) -> str:
    name_text = ", ".join(str(name) for name in names)
    pos_text = ", ".join(f"{float(value):.6f}" for value in positions)
    return (
        f'ros2 topic pub --once {topic} sensor_msgs/msg/JointState '
        f'"{{name: [{name_text}], position: [{pos_text}]}}"'
    )


def default_reference_links(side: str) -> List[str]:
    if side == "left":
        return ["lh_index_distal", "lh_middle_distal", "lh_ring_distal", "lh_pinky_distal"]
    if side == "right":
        return ["rh_index_distal", "rh_middle_distal", "rh_ring_distal", "rh_pinky_distal"]
    raise ValueError(f"unknown arm side: {side}")


def find_default_urdf() -> Path:
    candidates = [
        Path("/home/wheeltec/dpsk_ros2/src/dpsk_registered_rgbd_grasp/config/robot/dpsk_robot_girl_urdf.urdf"),
        Path("/home/richard/dpsk_ros2/src/dpsk_registered_rgbd_grasp/config/robot/dpsk_robot_girl_urdf.urdf"),
    ]
    for candidate in candidates:
        if candidate.exists():
            return candidate
    return candidates[-1]


def _arm_signs(side: str) -> List[float]:
    if side == "left":
        return list(LEFT_ARM_COMMAND_SIGNS)
    if side == "right":
        return list(RIGHT_ARM_COMMAND_SIGNS)
    raise ValueError(f"unknown arm side: {side}")


def _resolve_hardware_zero(hardware_zero_rad: Optional[Sequence[float]]) -> List[float]:
    if hardware_zero_rad is None:
        return [0.0, 0.0, 0.0, 0.0]
    values = [float(item) for item in hardware_zero_rad]
    if len(values) != 4:
        raise ValueError(f"hardware_zero_rad must have 4 values, got {len(values)}")
    return values


def _rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def _axis_angle_matrix(axis: Sequence[float], angle: float) -> np.ndarray:
    vector = np.array(axis, dtype=np.float64)
    norm = float(np.linalg.norm(vector))
    if norm <= 0.0:
        return np.eye(3, dtype=np.float64)
    x, y, z = vector / norm
    c = math.cos(angle)
    s = math.sin(angle)
    one_c = 1.0 - c
    return np.array(
        [
            [c + x * x * one_c, x * y * one_c - z * s, x * z * one_c + y * s],
            [y * x * one_c + z * s, c + y * y * one_c, y * z * one_c - x * s],
            [z * x * one_c - y * s, z * y * one_c + x * s, c + z * z * one_c],
        ],
        dtype=np.float64,
    )


def _parse_vector(text: str, count: int, default: Sequence[float]) -> List[float]:
    if not text:
        return list(default)
    values = [float(item) for item in text.split()]
    if len(values) != count:
        raise ValueError(f"expected {count} values, got {len(values)} from {text!r}")
    return values


def _matrix_to_yaw(matrix: np.ndarray) -> float:
    return math.atan2(float(matrix[1, 0]), float(matrix[0, 0]))


class RobotArmKinematics:
    def __init__(self, urdf_path: str) -> None:
        self.urdf_path = Path(urdf_path)
        self.root = ET.parse(self.urdf_path).getroot()
        self.links: Dict[str, ET.Element] = {
            link.attrib["name"]: link
            for link in self.root.findall("link")
            if "name" in link.attrib
        }
        self.joints: Dict[str, ET.Element] = {
            joint.attrib["name"]: joint
            for joint in self.root.findall("joint")
            if "name" in joint.attrib
        }
        self.joints_by_child: Dict[str, ET.Element] = {
            joint.find("child").attrib["link"]: joint
            for joint in self.root.findall("joint")
            if joint.find("child") is not None and "link" in joint.find("child").attrib
        }
        self._arm_joint_names = {
            "left": self._select_arm_joints("left", LEFT_ARM_JOINT_CANDIDATES),
            "right": self._select_arm_joints("right", RIGHT_ARM_JOINT_CANDIDATES),
        }
        self._chain_joint_names = {
            "left": [LEFT_BASE_JOINT, *self._arm_joint_names["left"]],
            "right": [RIGHT_BASE_JOINT, *self._arm_joint_names["right"]],
        }

    def arm_joint_names(self, side: str) -> List[str]:
        self._validate_side(side)
        return list(self._arm_joint_names[side])

    def chain_joint_names(self, side: str) -> List[str]:
        self._validate_side(side)
        return list(self._chain_joint_names[side])

    def wrist_link_name(self, side: str) -> str:
        if side == "left":
            return LEFT_WRIST_LINK
        if side == "right":
            return RIGHT_WRIST_LINK
        raise ValueError(f"unknown arm side: {side}")

    def tool_offset_from_reference_links(
        self,
        side: str,
        reference_links: Sequence[str],
        include_inertial_origin: bool = False,
    ) -> List[float]:
        self._validate_side(side)
        links = [str(item) for item in reference_links if str(item)]
        if not links:
            raise RuntimeError("robot URDF tool reference link list is empty")
        root_link = self.wrist_link_name(side)
        points = [
            self.link_position_in_root(
                root_link=root_link,
                link_name=link_name,
                include_inertial_origin=include_inertial_origin,
            )
            for link_name in links
        ]
        scale = 1.0 / float(len(points))
        return [float(sum(point[index] for point in points) * scale) for index in range(3)]

    def link_position_in_root(
        self,
        root_link: str,
        link_name: str,
        include_inertial_origin: bool = False,
    ) -> List[float]:
        if root_link not in self.links:
            raise RuntimeError(f"URDF missing root link: {root_link}")
        if link_name not in self.links:
            raise RuntimeError(f"URDF missing reference link: {link_name}")

        chain: List[str] = []
        current = link_name
        while current != root_link:
            joint = self.joints_by_child.get(current)
            if joint is None or joint.find("parent") is None:
                raise RuntimeError(f"URDF chain from {root_link} to {link_name} is incomplete")
            chain.append(joint.attrib["name"])
            current = joint.find("parent").attrib["link"]
            if len(chain) > 128:
                raise RuntimeError(f"URDF chain from {root_link} to {link_name} is too long")

        transform = np.eye(4, dtype=np.float64)
        for joint_name in reversed(chain):
            transform = transform @ self._joint_transform(joint_name, 0.0)
        if include_inertial_origin:
            inertial = self.links[link_name].find("inertial")
            if inertial is not None:
                transform = transform @ self._element_origin_transform(inertial)
        return [float(value) for value in transform[:3, 3]]

    def fk(
        self,
        side: str,
        joint_positions: Sequence[float],
        tool_offset_xyz: Sequence[float],
    ) -> Tuple[np.ndarray, float]:
        transform = self._arm_chain_transform(side, joint_positions)
        offset = np.array(
            [
                float(tool_offset_xyz[0]),
                float(tool_offset_xyz[1]),
                float(tool_offset_xyz[2]),
                1.0,
            ],
            dtype=np.float64,
        )
        point = transform @ offset
        return point[:3], _matrix_to_yaw(transform[:3, :3])

    def _arm_chain_transform(self, side: str, joint_positions: Sequence[float]) -> np.ndarray:
        transform = np.eye(4, dtype=np.float64)
        joint_index = 0
        for name in self.chain_joint_names(side):
            joint = self.joints[name]
            if joint.attrib.get("type") == "revolute":
                transform = transform @ self._joint_transform(name, float(joint_positions[joint_index]))
                joint_index += 1
            else:
                transform = transform @ self._joint_transform(name, 0.0)
        return transform

    def _joint_transform(self, name: str, position: float) -> np.ndarray:
        joint = self.joints[name]
        transform = self._element_origin_transform(joint)
        if joint.attrib.get("type") == "revolute":
            axis_element = joint.find("axis")
            axis = (
                _parse_vector(axis_element.attrib.get("xyz", ""), 3, [0.0, 0.0, 1.0])
                if axis_element is not None
                else [0.0, 0.0, 1.0]
            )
            rotation = np.eye(4, dtype=np.float64)
            rotation[:3, :3] = _axis_angle_matrix(axis, position)
            transform = transform @ rotation
        return transform

    @staticmethod
    def _element_origin_transform(element: ET.Element) -> np.ndarray:
        transform = np.eye(4, dtype=np.float64)
        origin = element.find("origin")
        if origin is not None:
            xyz = _parse_vector(origin.attrib.get("xyz", ""), 3, [0.0, 0.0, 0.0])
            rpy = _parse_vector(origin.attrib.get("rpy", ""), 3, [0.0, 0.0, 0.0])
            transform[:3, :3] = _rpy_matrix(rpy[0], rpy[1], rpy[2])
            transform[:3, 3] = xyz
        return transform

    @staticmethod
    def _validate_side(side: str) -> None:
        if side not in ("left", "right"):
            raise ValueError(f"unknown arm side: {side}")

    def _select_arm_joints(self, side: str, candidates: Sequence[Sequence[str]]) -> List[str]:
        for names in candidates:
            if all(name in self.joints for name in names):
                return list(names)
        options = ", ".join("[" + ",".join(names) + "]" for names in candidates)
        raise RuntimeError(f"URDF does not contain a supported {side} arm joint set: {options}")
