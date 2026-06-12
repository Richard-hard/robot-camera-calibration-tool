# 左右手手眼标定工具

脚本位置：

```bash
/home/richard/tools/camera_extrinsic_calib_tools/handeye_calib/handeye_calib.py
```

## 功能

- 支持左手和右手分开标定，必须显式传 `--arm left` 或 `--arm right`。
- 支持两类手眼：
  - `eye-in-hand`：相机装在手/末端，输出 `gripper_frame -> camera_frame`。
  - `eye-to-hand`：相机固定在机器人外部或头部，标定板装在手/末端，输出 `base_frame -> camera_frame`。
- 采样阶段从 ROS2 读取：
  - RGB 图像和 CameraInfo。
  - `base_frame -> gripper_frame` TF。
  - 棋盘格在相机光学坐标系下的 PnP 位姿。
- 求解阶段使用 OpenCV `calibrateHandEye`，支持 `tsai`、`park`、`horaud`、`andreff`、`daniilidis`，默认 `auto` 全部尝试并按残差选择。
- 采样阶段默认按图像时间戳查询 TF，并对同一机械臂姿态下的相机 PnP 抖动和机器人 TF 抖动做门禁。
- 求解阶段默认按 2mm 平移目标、0.25deg 旋转目标做质量门禁，并执行多轮离群样本剔除和 bootstrap 稳定性复核。
- 输出 YAML 包含标定结果、静态 TF 命令、残差统计、运动覆盖度、离群样本、留一法稳定性和 bootstrap 稳定性。

## 2mm 精度目标说明

脚本默认把手眼结果按 `0.002m` 平移残差/稳定性目标进行质量检查。该目标是验收门禁，不代表任意现场硬件条件都能保证达到 2mm。真实精度主要取决于相机内参、RGB/深度对齐、棋盘尺寸和打印精度、角点清晰度、TF 时间同步、机械臂重复定位、TCP/末端 frame 是否准确，以及采样姿态覆盖度。

如果输出 `status: WARN`，不要直接覆盖运行态外参；先查看 `warnings`、`quality.translation_residual_m`、`quality.bootstrap`、`rejected_samples` 和每个样本的 `pnp_rms_px`。

## 运行环境

在机器人端运行前先进入 ROS 环境。41 机器人常用环境：

```bash
source /opt/ros/humble/setup.bash
source /home/wheeltec/dpsk_ros2/install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=8
export ROS_LOCALHOST_ONLY=0
unset CYCLONEDDS_URI
```

相机、机械臂 TF 和棋盘必须可见。当前默认棋盘为 `9x6` 内角点、`25mm` 边长。

## 左手 eye-to-hand 示例

相机固定，棋盘固定在左手末端：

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

求解：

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

## 右手 eye-to-hand 示例

相机固定，棋盘固定在右手末端：

```bash
python3 /home/richard/tools/camera_extrinsic_calib_tools/handeye_calib/handeye_calib.py capture \
--arm right \
--mode eye-to-hand \
--base-frame base_link \
--gripper-frame right_link3 \
--camera-frame camera_color_optical_frame \
--samples 18 \
--frames-per-pose 5 \
--tf-time-mode image_stamp \
--output-dataset /home/wheeltec/data/handeye_calib/right_eye_to_hand_001/samples.yaml \
--debug-images
```

如果使用旧 boy URDF 或运行态 TF 里右臂末端叫 `rght_link3`，把 `--gripper-frame right_link3` 改成：

```bash
--gripper-frame rght_link3
```

## eye-in-hand 示例

如果相机装在手/末端上，棋盘固定在环境中：

```bash
python3 /home/richard/tools/camera_extrinsic_calib_tools/handeye_calib/handeye_calib.py capture \
--arm left \
--mode eye-in-hand \
--base-frame base_link \
--gripper-frame left_link3 \
--camera-frame camera_color_optical_frame \
--samples 18 \
--frames-per-pose 5 \
--tf-time-mode image_stamp \
--output-dataset /home/wheeltec/data/handeye_calib/left_eye_in_hand_001/samples.yaml \
--debug-images
```

求解后的 `estimated_transform` 是 `left_link3 -> camera_color_optical_frame`，不能当成 `base_link -> camera_color_optical_frame` 使用。

## 采样要求

- 左手、右手必须分开采样、分开输出，不要混在一个 dataset。
- 推荐至少 15 到 25 个有效机械臂姿态样本；默认每个姿态采 5 帧并聚合成 1 个样本。
- 机械臂姿态要覆盖不同方向，至少包含明显非平行旋转轴；只平移或只小幅转动会被质量报告告警。
- 每次采样前保持机械臂稳定，棋盘完整入画，棋盘面积不要太小。
- 如果 `pnp_rms_px` 长期高于 `0.5px`，先检查内参、棋盘尺寸、角点清晰度和 RGB 畸变。

默认采样质量门禁：

- `--tf-time-mode image_stamp`：按图像时间戳查询 `base_frame -> gripper_frame` TF；如果现场 TF 缓存不足，可临时用 `image_stamp_or_latest` 诊断，但正式采样优先修复时间同步。
- `--frames-per-pose 5`：同一机械臂姿态采多帧并聚合，降低单帧角点/PnP 噪声。
- `--max-camera-jitter-m 0.0015`、`--max-camera-jitter-deg 0.15`：同一姿态下棋盘 PnP 位姿抖动超过阈值时跳过该样本。
- `--max-robot-jitter-m 0.0005`、`--max-robot-jitter-deg 0.05`：同一姿态下机器人 TF 抖动超过阈值时跳过该样本。

默认求解质量门禁：

- `--outlier-translation-m 0.006`、`--outlier-rotation-deg 1.0`、`--outlier-rejection-rounds 3`：最多 3 轮剔除残差明显偏大的样本。
- `--max-validation-translation-m 0.002`、`--max-validation-p95-translation-m 0.002`：中位数和平移 p95 残差按 2mm 目标验收。
- `--max-validation-rotation-deg 0.25`、`--max-validation-p95-rotation-deg 0.25`：中位数和 p95 旋转残差按 0.25deg 目标验收。
- `--bootstrap-iterations 100`、`--max-bootstrap-p95-translation-m 0.002`、`--max-bootstrap-p95-rotation-deg 0.25`：默认用随机子集重复求解 100 次，检查结果对样本选择是否稳定。

## 自检

```bash
python3 /home/richard/tools/camera_extrinsic_calib_tools/handeye_calib/handeye_calib.py self-test
```

自检会用合成数据验证 `eye-in-hand` 和 `eye-to-hand` 的矩阵方向，避免把 `base -> gripper`、`gripper -> base` 或 `camera -> target` 方向写反。
