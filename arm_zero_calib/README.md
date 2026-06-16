# Arm Joint Zero Calibration

This tool calibrates the hardware zero offsets for a 4-DOF DPSK arm.

It is an offline helper split from `dpsk_registered_rgbd_grasp/scripts`. It
prints manually reviewed ROS commands, writes a CSV template, solves
`hardware_zero_rad`, and writes a small YAML result. The scripts do not publish
ROS topics automatically.

## Model

```text
urdf = sign * (hardware_angle - hardware_zero_rad)
```

The signs are fixed in the tool:

- left: `[+1, +1, +1, -1]`
- right: `[+1, -1, -1, -1]`

## Files

```text
arm_zero_calib/
  calibrate_collect_samples.py
  calibrate_solve_arm_zero.py
  arm_zero_kinematics.py
  output/
```

Generated CSV/YAML files default to `arm_zero_calib/output/`.

## Generate Sample Poses

```bash
python3 /home/richard/tools/camera_extrinsic_calib_tools/arm_zero_calib/calibrate_collect_samples.py --side left --dry-run
python3 /home/richard/tools/camera_extrinsic_calib_tools/arm_zero_calib/calibrate_collect_samples.py --side left
```

The script prints `ros2 topic pub --once` commands and writes:

```text
/home/richard/tools/camera_extrinsic_calib_tools/arm_zero_calib/output/arm_zero_samples_left.csv
```

CSV columns:

```text
label,hw1,hw2,hw3,hw4,measured_x,measured_y,measured_z,notes
```

For each row, manually run the printed command only after safety review. After
the arm is stable, measure the same tool reference point in `base_link` and fill
`measured_x/y/z` in meters. Leave unsafe or unmeasured rows blank.

## Solve

```bash
python3 /home/richard/tools/camera_extrinsic_calib_tools/arm_zero_calib/calibrate_solve_arm_zero.py --side left --dry-run
python3 /home/richard/tools/camera_extrinsic_calib_tools/arm_zero_calib/calibrate_solve_arm_zero.py --side left
```

The solver searches the common DPSK URDF paths automatically:

```text
/home/wheeltec/dpsk_ros2/src/dpsk_registered_rgbd_grasp/config/robot/dpsk_robot_girl_urdf.urdf
/home/richard/dpsk_ros2/src/dpsk_registered_rgbd_grasp/config/robot/dpsk_robot_girl_urdf.urdf
```

If needed, pass the URDF explicitly:

```bash
python3 /home/richard/tools/camera_extrinsic_calib_tools/arm_zero_calib/calibrate_solve_arm_zero.py \
--side left \
--urdf /path/to/dpsk_robot_girl_urdf.urdf
```

The default tool reference links match the registered RGB-D planner:

```text
left:  lh_index_distal lh_middle_distal lh_ring_distal lh_pinky_distal
right: rh_index_distal rh_middle_distal rh_ring_distal rh_pinky_distal
```

Override them only when the measured physical point intentionally differs:

```bash
--reference-links lh_index_distal lh_middle_distal lh_ring_distal lh_pinky_distal
```

Default output:

```text
/home/richard/tools/camera_extrinsic_calib_tools/arm_zero_calib/output/arm_zero_calibration.yaml
```

## Acceptance

- Before calibration, RMS may be at the centimeter to decimeter level.
- After calibration, RMS should be close to manual measurement accuracy.
- If RMS is still above about `0.03m`, do not copy the result into runtime
  config. Recheck the measured point, `base_link` axes, sample coverage, URDF,
  reference links, and hardware signs.

## Robot-Side Usage

On the 41 robot, run the scripts from the copied tool directory after sourcing
the ROS environment only for the manually executed `ros2 topic pub` commands:

```bash
source /opt/ros/humble/setup.bash
source /home/wheeltec/dpsk_ros2/install/setup.bash
```

The Python scripts themselves are offline and only need `numpy` for solving.
