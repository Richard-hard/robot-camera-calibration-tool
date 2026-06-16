# ROS2 相机外参与机械臂标定工具

本仓库维护机器人视觉和抓取相关的独立标定工具。工具重点是明确坐标方向、保存可复核的 YAML/JSON/CSV 结果，并在复制到运行态配置前留出人工审查环节。

当前工具：

- 棋盘格 PnP 相机内参与外参标定
- AprilTag TF 相机外参标定
- 左右手手眼标定
- 机械臂关节硬件零位标定

## 目录结构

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
  arm_zero_calib/
    calibrate_collect_samples.py
    calibrate_solve_arm_zero.py
    arm_zero_kinematics.py
```

## 棋盘格 PnP

适用场景：已知棋盘在机器人参考坐标系下的位置，或只需要求相机相对自由棋盘坐标系的位姿。

主脚本：

```bash
python3 /home/richard/tools/camera_extrinsic_calib_tools/chessboard_pnp_extrinsic_calib/pnp_chessboard_extrinsic_calib.py
```

41 机器人已知棋盘位姿示例：

```bash
python3 /home/wheeltec/tools/pnp_chessboard_extrinsic_calib.py \
--use-default-base-board-pose \
--output-yaml /home/wheeltec/data/chessboard_pnp_extrinsic_calib/run_name/chessboard_extrinsic_result.yaml
```

辅助脚本：

- `capture_chessboard_images.py`：从 ROS RGB topic 保存可复用图片集。
- `scan_chessboard_extrinsic_candidates.py`：扫描角点顺序和棋盘位姿候选。
- `validate_chessboard_extrinsic.py`：验证重投影、一致性和离群样本。

## AprilTag TF

适用场景：已准确知道 AprilTag 在 `base_link` 下的位姿，需要快速检查相机外参。

```bash
python3 /home/richard/tools/camera_extrinsic_calib_tools/apriltag_tf_camera_extrinsic_calib/apriltag_tf_camera_extrinsic_calib.py \
--tag-child-frame tag36h11:0 \
--tag-center-in-base X Y Z \
--tag-rpy-in-base ROLL PITCH YAW \
--output-path /home/wheeltec/data/apriltag_tf_camera_extrinsic_calib/run_name/apriltag_tf_camera_extrinsic_result.json
```

AprilTag 结果精度受 `base_link -> tag` 实测精度强约束。如果 tag 中心或姿态只是粗测，应把输出当诊断，不要直接覆盖正式相机外参。

## 左右手手眼标定

适用场景：相机装在手/末端，或固定相机观察安装在左手/右手末端的棋盘。

主脚本：

```bash
python3 /home/richard/tools/camera_extrinsic_calib_tools/handeye_calib/handeye_calib.py
```

模式：

- `eye-in-hand`：相机装在手上，输出 `gripper_frame -> camera_frame`。
- `eye-to-hand`：固定相机观察手上标定板，输出 `base_frame -> camera_frame`。

左手 `eye-to-hand` 采样：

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

左手求解：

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

右手把参数改为：

```bash
--arm right --gripper-frame right_link3
```

如果运行态旧 URDF 右臂末端 frame 叫 `rght_link3`，显式传：

```bash
--gripper-frame rght_link3
```

左右手数据集不要混用。

## 机械臂关节硬件零位标定

适用场景：硬件角和 URDF 角之间存在系统性零位偏差，需要解出每个关节的 `hardware_zero_rad`。

模型：

```text
urdf = sign * (hardware_angle - hardware_zero_rad)
```

脚本不会自动发布 ROS topic，只打印待人工审查的 `ros2 topic pub --once` 命令。

生成采集模板：

```bash
python3 /home/richard/tools/camera_extrinsic_calib_tools/arm_zero_calib/calibrate_collect_samples.py --side left --dry-run
python3 /home/richard/tools/camera_extrinsic_calib_tools/arm_zero_calib/calibrate_collect_samples.py --side left
```

默认 CSV：

```text
/home/richard/tools/camera_extrinsic_calib_tools/arm_zero_calib/output/arm_zero_samples_left.csv
```

现场逐条审查并执行打印出的命令，机械臂稳定后，把同一工具参考点在 `base_link` 下的实测 `x/y/z` 填入 CSV 的 `measured_x/measured_y/measured_z`，单位米。

求解零位：

```bash
python3 /home/richard/tools/camera_extrinsic_calib_tools/arm_zero_calib/calibrate_solve_arm_zero.py --side left --dry-run
python3 /home/richard/tools/camera_extrinsic_calib_tools/arm_zero_calib/calibrate_solve_arm_zero.py --side left
```

默认输出：

```text
/home/richard/tools/camera_extrinsic_calib_tools/arm_zero_calib/output/arm_zero_calibration.yaml
```

求解脚本会自动查找常见 DPSK URDF 路径，也可以显式传：

```bash
--urdf /path/to/dpsk_robot_girl_urdf.urdf
```

验收口径：

- 标定后 RMS 应接近现场手动量测精度。
- 如果 RMS 仍大于约 `0.03m`，不要复制到运行态配置；先复查量测点一致性、`base_link` 坐标轴、姿态覆盖、URDF、reference links 和硬件符号。

## 运行环境

41 机器人常用 ROS 环境：

```bash
source /opt/ros/humble/setup.bash
source /home/wheeltec/dpsk_ros2/install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=41
export ROS_LOCALHOST_ONLY=0
unset CYCLONEDDS_URI
```

共享标定数据目录：

```text
本机: /home/richard/data/share
机器人: /home/wheeltec/data
```

## 自检

```bash
python3 /home/richard/tools/camera_extrinsic_calib_tools/handeye_calib/handeye_calib.py self-test
python3 /home/richard/tools/camera_extrinsic_calib_tools/chessboard_pnp_extrinsic_calib/validate_chessboard_extrinsic.py --self-test
python3 /home/richard/tools/camera_extrinsic_calib_tools/apriltag_tf_camera_extrinsic_calib/apriltag_tf_camera_extrinsic_calib.py --self-test
python3 /home/richard/tools/camera_extrinsic_calib_tools/arm_zero_calib/calibrate_collect_samples.py --side left --dry-run
```
