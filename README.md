# ROS2 Camera Extrinsic Calibration

A ROS2-based camera extrinsic calibration toolkit for robotic perception systems.

This project provides multiple camera extrinsic calibration methods for robot perception and manipulation tasks.

## Features

* Support multiple calibration methods

  * PnP-based calibration
  * AprilTag-based calibration
* Generate camera extrinsic parameters

  * translation (x, y, z)
  * rotation (roll, pitch, yaw)
* Export ROS2 TF transforms
* Save calibration results as YAML
* Compatible with custom robot URDF models
* Easy integration with robotic grasping systems

---

# Calibration Methods

## 1. PnP Calibration

Perspective-n-Point (PnP) calibration estimates camera pose from known 3D object points and corresponding 2D image points.

### Workflow

1. Detect calibration board corners
2. Match 2D image points with 3D world coordinates
3. Solve camera pose using OpenCV `solvePnP`
4. Convert result to ROS2 TF transform

### Advantages

* High accuracy
* Flexible calibration board design
* Suitable for controlled environments

### Applications

* Fixed camera calibration
* Robot workspace alignment
* Eye-to-hand calibration

---

## 2. AprilTag Calibration

AprilTag-based calibration estimates camera extrinsic parameters using fiducial markers.

### Workflow

1. Detect AprilTag markers
2. Estimate tag pose
3. Compute camera-to-world transform
4. Publish ROS2 TF tree

### Advantages

* Fast deployment
* Robust detection
* Real-time pose estimation
* Suitable for dynamic environments

### Applications

* Mobile robots
* Multi-camera systems
* Rapid deployment scenarios
* Real-time localization

---

# Output Example

Calibration results:

```yaml
translation:
  x: 0.125
  y: -0.032
  z: 0.842

rotation:
  roll: 0.012
  pitch: -1.571
  yaw: 3.140
```

Generated TF:

```text
world -> camera_link
```

---

# System Architecture

```text
Camera Image
      │
      ▼
Calibration Method
(PnP / AprilTag)
      │
      ▼
Extrinsic Solver
      │
      ▼
xyz + rpy
      │
      ▼
ROS2 TF Publisher
```

---

# Environment

* Ubuntu 22.04
* ROS2 Humble
* OpenCV
* AprilTag
* Python / C++

---

# Applications

* Robot grasping
* Vision-guided manipulation
* Camera-to-robot alignment
* Multi-sensor fusion
* Simulation-to-real deployment

---

# Future Work

* ArUco marker support
* GUI calibration tool
* Automatic optimization
* Multi-camera calibration
* Gazebo integration
* RViz visualization tools
