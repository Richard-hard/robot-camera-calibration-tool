# ROS2 Camera Extrinsic Calibration Tools

ROS2 camera extrinsic calibration tools for robot vision and grasping.

This repository currently maintains three practical calibration paths:

- Chessboard PnP camera extrinsic calibration
- AprilTag TF camera extrinsic calibration
- Left/right hand-eye calibration

The tools are designed around explicit frame directions and saved YAML/JSON
results, so calibration data can be reviewed, replayed, and compared before it
is copied into a robot runtime package.

## Tool Layout

```text
camera_extrinsic_calib_tools/
  chessboard_pnp_extrinsic_calib/
    pnp_chessboard_extrinsic_calib.py
    capture_chessboard_images.py
    scan_chessboard_extrinsic_candidates.py
    validate_chessboard_extrinsic.py
  apriltag_tf_camera_extrinsic_calib/
    apriltag_tf_camera_extrinsic_calib.py
  handeye_calib/
    handeye_calib.py
```

## Chessboard PnP

Use this when a chessboard pose in the robot reference frame is known, or when
you need a high-quality camera pose relative to a free chessboard frame.

Main script:

```bash
python3 /home/richard/tools/camera_extrinsic_calib_tools/chessboard_pnp_extrinsic_calib/pnp_chessboard_extrinsic_calib.py
```

Typical 41 robot known-board run:

```bash
python3 /home/wheeltec/tools/pnp_chessboard_extrinsic_calib.py \
--use-default-base-board-pose \
--output-yaml /home/wheeltec/data/chessboard_pnp_extrinsic_calib/run_name/chessboard_extrinsic_result.yaml
```

Useful companion tools:

- `capture_chessboard_images.py`: save reusable image sets from ROS RGB topics.
- `scan_chessboard_extrinsic_candidates.py`: scan corner order and board pose candidates.
- `validate_chessboard_extrinsic.py`: validate reprojection, repeatability, and outliers.

## AprilTag TF

Use this for quick camera extrinsic checks when an AprilTag pose in
`base_link` is accurately known.

Main script:

```bash
python3 /home/richard/tools/camera_extrinsic_calib_tools/apriltag_tf_camera_extrinsic_calib/apriltag_tf_camera_extrinsic_calib.py \
--tag-child-frame tag36h11:0 \
--tag-center-in-base X Y Z \
--tag-rpy-in-base ROLL PITCH YAW \
--output-path /home/wheeltec/data/apriltag_tf_camera_extrinsic_calib/run_name/apriltag_tf_camera_extrinsic_result.json
```

AprilTag results are only as accurate as the measured `base_link -> tag` pose.
If the tag center or RPY is rough, treat the result as a diagnostic check rather
than a formal camera extrinsic.

## Left/Right Hand-Eye

Use this when the camera is related to a robot hand/gripper, or when a fixed
camera observes a calibration board mounted on the left or right hand.

Main script:

```bash
python3 /home/richard/tools/camera_extrinsic_calib_tools/handeye_calib/handeye_calib.py
```

Supported modes:

- `eye-in-hand`: camera mounted on the hand; result is `gripper_frame -> camera_frame`.
- `eye-to-hand`: fixed camera observing a board on the hand; result is `base_frame -> camera_frame`.

Left hand `eye-to-hand` capture:

```bash
python3 /home/richard/tools/camera_extrinsic_calib_tools/handeye_calib/handeye_calib.py capture \
--arm left \
--mode eye-to-hand \
--base-frame base_link \
--gripper-frame left_link3 \
--camera-frame camera_color_optical_frame \
--samples 18 \
--frames-per-pose 5 \
--tf-time-mode image_stamp \
--output-dataset /home/wheeltec/data/handeye_calib/left_eye_to_hand_001/samples.yaml \
--debug-images
```

Left hand solve:

```bash
python3 /home/richard/tools/camera_extrinsic_calib_tools/handeye_calib/handeye_calib.py solve \
--arm left \
--mode eye-to-hand \
--base-frame base_link \
--gripper-frame left_link3 \
--camera-frame camera_color_optical_frame \
--input-dataset /home/wheeltec/data/handeye_calib/left_eye_to_hand_001/samples.yaml \
--output-yaml /home/wheeltec/data/handeye_calib/left_eye_to_hand_001/result.yaml \
--leave-one-out
```

Right hand uses the same commands with:

```bash
--arm right --gripper-frame right_link3
```

If a runtime URDF uses the older right-tip frame name, explicitly pass:

```bash
--gripper-frame rght_link3
```

Left and right datasets must not be mixed. Use separate output directories for
each arm and each mode.

## Accuracy Notes

- Prefer 15 to 25 distinct robot poses for hand-eye calibration.
- Use non-parallel wrist/hand rotations; small translations alone are not enough.
- Keep the calibration board stable and fully visible for each sample.
- For 2mm-level hand-eye work, keep the default `--tf-time-mode image_stamp`,
  collect multiple frames per pose, and let the capture jitter gates reject
  unstable camera PnP or robot TF samples.
- The hand-eye solver defaults to a `0.002m` translation quality target,
  `0.25deg` rotation target, 3 rounds of outlier rejection, and 100 bootstrap
  stability iterations. Treat `status: WARN` as a failed acceptance check until
  the underlying warning is understood.
- Check PnP RMS, motion diversity, residuals, rejected samples, leave-one-out
  stability, and `quality.bootstrap` before accepting a result.
- Do not overwrite runtime camera extrinsics until the result has been reviewed.

## Environment

Typical 41 robot ROS environment:

```bash
source /opt/ros/humble/setup.bash
source /home/wheeltec/dpsk_ros2/install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=8
export ROS_LOCALHOST_ONLY=0
unset CYCLONEDDS_URI
```

Shared calibration data path:

```text
local: /home/richard/data/share
robot: /home/wheeltec/data
```

## Self-Tests

```bash
python3 /home/richard/tools/camera_extrinsic_calib_tools/handeye_calib/handeye_calib.py self-test
python3 /home/richard/tools/camera_extrinsic_calib_tools/chessboard_pnp_extrinsic_calib/validate_chessboard_extrinsic.py --self-test
python3 /home/richard/tools/camera_extrinsic_calib_tools/apriltag_tf_camera_extrinsic_calib/apriltag_tf_camera_extrinsic_calib.py --self-test
```
