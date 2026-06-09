# AprilTag TF 相机外参标定脚本

脚本位置：

```bash
/home/wheeltec/tools/apriltag_tf_camera_extrinsic_calib.py
```

本地维护源：

```bash
/home/richard/tmp/apriltag_tf_camera_extrinsic_calib/apriltag_tf_camera_extrinsic_calib.py
```

共享数据目录：

```bash
本机: /home/richard/data/share
41 端: /home/wheeltec/data
```

两端目录通过 NFS 共享，同步标定数据时优先写入共享目录，不需要再用 scp。

## 功能

- 从 `/tf` 采集 `camera_color_optical_frame -> tag36h11:0` 多帧样本并求平均。
- 自动尝试启动 `image_proc/rectify_node` 和 `apriltag_ros/apriltag_node`。
- 根据已知 `base_link -> tag` 位姿求解：
  - `base_link -> camera_color_optical_frame`
  - `base_link -> camera_link`
- 终端直接打印相机在 `base_link` 下的 `xyz`、`rpy`、四元数和静态 TF 命令。
- 可传棋盘外参 YAML 做对照，输出平移/旋转误差、阈值告警和 tag 位姿反推诊断。

## 运行环境

在 41 机器人上执行前先 source ROS 环境：

```bash
source /opt/ros/humble/setup.bash
source /home/wheeltec/dpsk_ros2/install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=8
export ROS_LOCALHOST_ONLY=0
unset CYCLONEDDS_URI
```

相机需要先运行；脚本不会自动启动 Gemini/Astra 相机节点。

## 基本命令

当前 41 机器人 tag0 粗测中心运行方式：

```bash
python3 /home/wheeltec/tools/apriltag_tf_camera_extrinsic_calib.py \
--tag-child-frame tag36h11:0 \
--tag-center-in-base 0.73 -0.02 0.31 \
--sample-count 60 \
--timeout-sec 10 \
--compare-calibration-yaml /home/wheeltec/data/chessboard_pnp_extrinsic_calib/board_center_066_0_069_20260609/chessboard_extrinsic_result.yaml \
--output-path /home/wheeltec/data/apriltag_tf_camera_extrinsic_calib/run_name/apriltag_tf_camera_extrinsic_result.json
```

如果已精确测量 tag 在 `base_link` 下的姿态，必须显式传入：

```bash
python3 /home/wheeltec/tools/apriltag_tf_camera_extrinsic_calib.py \
--tag-child-frame tag36h11:0 \
--tag-center-in-base X Y Z \
--tag-rpy-in-base ROLL PITCH YAW \
--compare-calibration-yaml /home/wheeltec/data/chessboard_pnp_extrinsic_calib/board_center_066_0_069_20260609/chessboard_extrinsic_result.yaml \
--output-path /home/wheeltec/data/apriltag_tf_camera_extrinsic_calib/run_name/apriltag_tf_camera_extrinsic_result.json
```

## 关键参数

- `--tag-center-in-base X Y Z`：tag 中心在 `base_link` 下的位置，单位米。
- `--tag-rpy-in-base R P Y`：`base_link -> tag` 的实际 RPY，单位弧度；传入后不再枚举理想竖直姿态。
- `--tag-x-in-base` / `--tag-y-in-base`：只适合标签严格竖直、且只知道 tag 坐标轴方向的场景。
- `--link-optical-source standard`：默认值，使用标准 ROS `camera_link -> optical` 零平移旋转，和棋盘 PnP 脚本输出一致。
- `--link-optical-source tf`：使用相机驱动 TF 中的 `camera_link -> camera_color_frame -> camera_color_optical_frame`，包含驱动偏移；只用于复核旧结果。
- `--max-compare-translation-error-m`：对照棋盘外参时的平移告警阈值，默认 `0.05`。
- `--max-compare-rotation-error-deg`：对照棋盘外参时的旋转告警阈值，默认 `2.0`。
- `--fail-on-large-compare-error`：超过阈值时返回退出码 `3`。

## 输出怎么看

终端摘要会打印：

```text
camera_color_optical_frame in base_link translation=[...] rpy=[...] quat=[...]
camera_link in base_link translation=[...] rpy=[...] quat=[...]
compare vs existing calibration optical_trans_err=... optical_rot_err=... link_trans_err=... link_rot_err=...
camera_link xyz = [...] m
camera_link rpy = [...] rad
camera_color_optical_frame xyz = [...] m
camera_color_optical_frame rpy = [...] rad
```

JSON 中的关键字段：

- `estimated_camera_optical_in_base`
- `estimated_camera_link_in_base`
- `compare_vs_existing_calibration`
- `diagnostics.tag_pose_inferred_from_compare_calibration`
- `diagnostics.tag_center_delta_norm_m`
- `diagnostics.tag_orientation_error_vs_inferred_deg`

如果出现 `WARNING: AprilTag result differs from compare calibration beyond thresholds`，不要把这次 AprilTag 结果写入业务外参配置；先检查 tag 中心、tag 姿态、标签尺寸、frame 名和相机是否移动。

## 2026-06-09 修正结论

这次排查到两个问题：

- 旧脚本只枚举理想竖直标签姿态，不能表达现场标签实际约 `4 deg` 的倾斜。
- 旧脚本输出 `camera_link` 时默认使用相机驱动 TF 偏移，而棋盘脚本的 `camera_link` 使用标准 ROS link-to-optical 零平移定义，两边定义不一致。

修正后：

- 默认 `--link-optical-source standard`，与棋盘脚本一致。
- 新增 `--tag-rpy-in-base`，可以使用实测 tag 姿态。
- 粗测中心 `(0.73,-0.02,0.31)` 仍与棋盘结果差约 `18 cm / 4 deg`，诊断反推 tag 中心约为 `(0.932,0.045,0.360)`，说明主要问题是 tag 位姿输入不准，不是 TF 抖动。
- 使用反推 tag 中心和 RPY 回放时，与棋盘外参差约 `1.7 mm / 0.067 deg`，说明修正后的变换链路是自洽的。

正式高精度外参仍以棋盘标定结果为准。AprilTag 方案要作为正式外参，必须先精确测量 `base_link -> tag` 的中心和 RPY，或把 tag 固定在已知坐标系的刚性工装上。

## 自检

```bash
python3 /home/wheeltec/tools/apriltag_tf_camera_extrinsic_calib.py --self-test
```
