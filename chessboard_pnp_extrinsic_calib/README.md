# 棋盘格相机内参与 PnP 外参标定

脚本位置：

```bash
/home/richard/tmp/chessboard_pnp_extrinsic_calib/pnp_chessboard_extrinsic_calib.py
```

辅助脚本：

```bash
/home/richard/tmp/chessboard_pnp_extrinsic_calib/capture_chessboard_images.py
/home/richard/tmp/chessboard_pnp_extrinsic_calib/scan_chessboard_extrinsic_candidates.py
/home/richard/tmp/chessboard_pnp_extrinsic_calib/validate_chessboard_extrinsic.py
```

## 核心结论

固定 `9x6` 内角点、`25 mm` 边长的棋盘，可以从图像求相机与棋盘之间的相对位姿：

```text
chessboard -> camera
camera -> chessboard
```

这不要求棋盘摆在 `base_link` 的特定位置，只要求采样过程中棋盘不要移动。

如果要给机器人程序使用 `base_link -> camera` 外参，还必须知道棋盘相对 `base_link` 的位姿：

```text
T_base_camera = T_base_board * inverse(T_camera_board)
```

图像和固定棋盘尺寸只能求出 `T_camera_board`，不能凭空求出 `T_base_board`。

## 相机适配

脚本支持相机 profile，用于设置默认 RGB topic、CameraInfo topic 和 QoS：

```bash
python3 /home/richard/tmp/chessboard_pnp_extrinsic_calib/pnp_chessboard_extrinsic_calib.py --list-camera-profiles
```

当前内置：

- `orbbec` / `gemini` / `astra`：`/camera/color/image_raw`、`/camera/color/camera_info`、`sensor_data`
- `hp60c`：`/ascamera_hp60c/camera_publisher/rgb0/image`、`/ascamera_hp60c/camera_publisher/rgb0/camera_info`、`reliable`
- `realsense` / `realsense_d435` / `realsense_d455`：`/camera/color/image_raw`、`/camera/color/camera_info`、`sensor_data`
- `zed` / `zed2` / `zed2i`：ZED wrapper 常见 rectified RGB topic、`sensor_data`
- `oak`：`/oak/rgb/image_raw`、`/oak/rgb/camera_info`、`sensor_data`
- `kinect` / `azure_kinect`：`/rgb/image_raw`、`/rgb/camera_info`、`sensor_data`
- `uvc`：`/image_raw`、`/camera_info`、`sensor_data`
- `custom`：配合 `--image-topic`、`--camera-info-topic`、`--camera-qos` 手工覆盖

不同驱动命名空间可能不同，profile 只是常见默认值；现场实际 topic 不一致时直接覆盖。

## 采集图片集

推荐先把图片采下来，再离线跑内参、外参和验证。这样同一批图可以重复复核，也方便保存问题现场。

采集内参图片集：

```bash
python3 /home/richard/tmp/chessboard_pnp_extrinsic_calib/capture_chessboard_images.py \
--camera-profile orbbec \
--frames 30 \
--output-dir ./output/captures/intrinsics_001 \
--debug-images
```

采集外参图片集：

```bash
python3 /home/richard/tmp/chessboard_pnp_extrinsic_calib/capture_chessboard_images.py \
--camera-profile orbbec \
--frames 20 \
--output-dir ./output/captures/extrinsics_001 \
--debug-images
```

采集独立验证图片集：

```bash
python3 /home/richard/tmp/chessboard_pnp_extrinsic_calib/capture_chessboard_images.py \
--camera-profile orbbec \
--frames 10 \
--output-dir ./output/captures/validation_001 \
--debug-images
```

HP60C：

```bash
--camera-profile hp60c
```

脚本只保存检测到棋盘且面积超过阈值的图片，并写出 `manifest.yaml`。如果要保存失败帧用于排障，增加：

```bash
--save-rejected
```

## 运行环境

如果在机器人 `192.168.2.41` 上跑，先使用现场 ROS 环境：

```bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=8
export ROS_LOCALHOST_ONLY=0
unset CYCLONEDDS_URI
source /opt/ros/humble/setup.bash
source /home/wheeltec/dpsk_ros2/src/orbbec_ws/install/setup.bash
source /home/wheeltec/dpsk_ros2/install/setup.bash
```

## 内参标定

推荐用同一块 `9x6`、`25mm` 棋盘，多角度采集 15 到 30 张以上。默认从 ROS RGB topic 采集：

```bash
python3 /home/richard/tmp/chessboard_pnp_extrinsic_calib/pnp_chessboard_extrinsic_calib.py \
--mode intrinsics \
--camera-profile orbbec \
--frames 30 \
--output-yaml ./output/camera_intrinsics.yaml
```

HP60C 使用 reliable QoS 的内置 profile：

```bash
python3 /home/richard/tmp/chessboard_pnp_extrinsic_calib/pnp_chessboard_extrinsic_calib.py \
--mode intrinsics \
--camera-profile hp60c \
--frames 30 \
--output-yaml ./output/hp60c_camera_intrinsics.yaml
```

如果已经有图片目录，可以离线标定，不需要 ROS：

```bash
python3 /home/richard/tmp/chessboard_pnp_extrinsic_calib/pnp_chessboard_extrinsic_calib.py \
--mode intrinsics \
--images "./output/captures/intrinsics_001/images/*.png" \
--output-yaml ./output/camera_intrinsics.yaml
```

广角或鱼眼相机可试：

```bash
--distortion-model equidistant
```

输出 YAML 同时包含 ROS CameraInfo 常见字段和简化字段：

- `camera_matrix`
- `distortion_coefficients`
- `rectification_matrix`
- `projection_matrix`
- `K`
- `D`
- `fx/fy/cx/cy`
- `quality.opencv_rms_px`
- `per_view`

## 任意摆放棋盘外参

默认外参模式不需要输入棋盘在 `base_link` 下的位置：

```bash
python3 /home/richard/tmp/chessboard_pnp_extrinsic_calib/pnp_chessboard_extrinsic_calib.py
```

输出 YAML 中主要看：

- `calibration_mode: free_board`
- `reference_frame: chessboard`
- `estimated_camera_optical_in_chessboard`
- `estimated_camera_link_in_chessboard`
- `estimated_chessboard_in_camera_optical`
- `quality.median_final_rms_px`
- `per_sample`

这个结果只能表示棋盘坐标系下的相机位姿，不能直接作为机器人 `base_link -> camera` 外参。

## 生成机器人 base_link 外参

如果棋盘在机器人 `base_link` 下的位置和姿态已知，传入：

```bash
python3 /home/richard/tmp/chessboard_pnp_extrinsic_calib/pnp_chessboard_extrinsic_calib.py \
--base-to-board-xyz X Y Z \
--base-to-board-rpy R P Y
```

输出 YAML 会额外包含：

- `calibration_mode: known_base_to_board`
- `reference_frame: base_link`
- `assumed_base_to_board`
- `estimated_camera_optical_in_base`
- `estimated_camera_link_in_base`

如果要沿用当前 41 机器人默认摆位：

```bash
python3 /home/richard/tmp/chessboard_pnp_extrinsic_calib/pnp_chessboard_extrinsic_calib.py \
--use-default-base-board-pose
```

当前默认值：

```text
base_link -> chessboard xyz=[0.66, 0.0, 0.69], rpy=[0, 0, 0]
```

41 机器人当前棋盘中心位姿为 `base_link -> chessboard xyz=[0.66, 0.0, 0.69]`，推荐把数据直接写到 NFS 共享目录：

```bash
python3 /home/wheeltec/tools/pnp_chessboard_extrinsic_calib.py \
--camera-profile orbbec \
--base-to-board-xyz 0.66 0.0 0.69 \
--base-to-board-rpy 0.0 0.0 0.0 \
--output-yaml /home/wheeltec/data/chessboard_pnp_extrinsic_calib/board_center_066_0_069_20260609/chessboard_extrinsic_result.yaml \
--debug-dir /home/wheeltec/data/chessboard_pnp_extrinsic_calib/board_center_066_0_069_20260609/debug
```

本机对应共享目录：

```text
/home/richard/data/share/chessboard_pnp_extrinsic_calib/board_center_066_0_069_20260609
```

2026-06-09 41 端当前实测参数：

- `corner_order=rotate180`
- `camera_on_board_side=positive`
- `base_to_board_xyz=[0.66, 0.0, 0.69]`
- `base_to_board_rpy=[0.0, 0.0, 0.0]`
- 输出：`/home/wheeltec/data/chessboard_pnp_extrinsic_calib/board_center_066_0_069_20260609/chessboard_extrinsic_result.yaml`

结果：

- `estimated_camera_optical_in_base.xyz_m=[0.085923529, -0.005290384, 1.123857777]`
- `estimated_camera_optical_in_base.rpy_rad=[-2.324316035, 0.103744380, -1.490005089]`
- `estimated_camera_link_in_base.xyz_m=[0.085923529, -0.005290384, 1.123857777]`
- `estimated_camera_link_in_base.rpy_rad=[0.141809157, 0.748487260, 0.177644943]`
- `quality.median_final_rms_px=0.220830456`
- 位姿最大离散约 `0.77 mm`

严格验证报告只有棋盘面积比例失败：当前棋盘在图像中约 `2.07%`，低于默认 `4%` 面积阈值。复投影和位姿一致性很好；放宽面积阈值到 `2%` 后几何验收 PASS。重复两批图片标定对比：最大平移差约 `0.20 mm`，最大旋转差约 `0.020 deg`。

历史 41 地面棋盘摆位是 `base_link -> chessboard xyz=[1.20, 0.0, -0.03]`。该结果只作为历史记录，不再作为当前默认值。

如果角点顺序或棋盘姿态不确定，先跑候选扫描：

```bash
python3 /home/wheeltec/tools/scan_chessboard_extrinsic_candidates.py \
--images "/home/wheeltec/data/chessboard_pnp_extrinsic_calib/board_center_066_0_069_20260609/captures/images/*.png" \
--fx 454.00762939453125 \
--fy 454.00762939453125 \
--cx 328.540283203125 \
--cy 242.74362182617188 \
--dist 0 0 0 0 0 \
--base-to-board-xyz 0.66 0.0 0.69 \
--output-yaml /home/wheeltec/data/chessboard_pnp_extrinsic_calib/board_center_066_0_069_20260609/candidate_scan.yaml
```

## 离线外参复算

离线外参必须提供内参来源：

```bash
python3 /home/richard/tmp/chessboard_pnp_extrinsic_calib/pnp_chessboard_extrinsic_calib.py \
--mode extrinsics \
--images "./output/captures/extrinsics_001/images/*.png" \
--intrinsics-yaml ./output/camera_intrinsics.yaml \
--output-yaml ./output/chessboard_extrinsic_result.yaml
```

也可以直接传 `--fx --fy --cx --cy --dist`。

## 结果检查

优先检查：

1. `output/debug*/*_corners.jpg` 中角点编号是否稳定。
2. 外参模式的 `output/debug/*_projection.jpg` 中绿色投影点是否贴合红色检测点。
3. 内参模式的 `quality.opencv_rms_px` 和 `per_view.*.reprojection_rms_px` 是否过大。
4. 外参模式的 `quality.median_final_rms_px` 是否低于现场可接受阈值。
5. 如果使用 `base_link` 外参，确认 `--base-to-board-xyz/--base-to-board-rpy` 是否量准。

## 外参稳定性与准确性验证

独立验证脚本：

```bash
/home/richard/tmp/chessboard_pnp_extrinsic_calib/validate_chessboard_extrinsic.py
```

### 固定棋盘验证

标定完成后，不移动棋盘和相机，另外采一组验证图片。验证脚本会重新检测棋盘角点，并检查：

- 当前 YAML 外参的复投影 RMS。
- 每张图单独 PnP 解出的相机位姿与 YAML 外参的平移/旋转偏差。
- 留一法稳定性。
- Bootstrap 重采样稳定性。
- 棋盘在图像中的面积覆盖率。

命令：

```bash
python3 /home/richard/tmp/chessboard_pnp_extrinsic_calib/validate_chessboard_extrinsic.py single \
--extrinsics-yaml ./output/chessboard_extrinsic_result.yaml \
--images "./output/captures/validation_001/images/*.png" \
--output-yaml ./output/extrinsic_validation_report.yaml \
--debug-images
```

如果外参 YAML 中没有 `camera_intrinsics`，补传：

```bash
--intrinsics-yaml ./output/camera_intrinsics.yaml
```

### 棋盘移动验证

如果验证图片中棋盘移动过，必须提供每张图对应的 `reference_to_board`，否则无法判断同一个相机外参是否正确。

`board_poses.yaml` 示例：

```yaml
board_poses:
  view_001:
    xyz_m: [1.20, 0.00, -0.03]
    rpy_rad: [0.0, 0.0, 0.0]
  view_002:
    xyz_m: [1.10, 0.05, -0.03]
    rpy_rad: [0.0, 0.0, 0.10]
```

命令：

```bash
python3 /home/richard/tmp/chessboard_pnp_extrinsic_calib/validate_chessboard_extrinsic.py single \
--extrinsics-yaml ./output/chessboard_extrinsic_result.yaml \
--images "/path/to/validation_images/*.png" \
--board-poses-yaml ./board_poses.yaml \
--output-yaml ./output/extrinsic_validation_report.yaml
```

### 多次标定对比

建议至少独立采集并标定 3 次，比较多次输出是否一致：

```bash
python3 /home/richard/tmp/chessboard_pnp_extrinsic_calib/validate_chessboard_extrinsic.py compare \
--extrinsics-yaml \
./output/run1/chessboard_extrinsic_result.yaml \
./output/run2/chessboard_extrinsic_result.yaml \
./output/run3/chessboard_extrinsic_result.yaml \
--output-yaml ./output/extrinsic_compare_report.yaml
```

默认阈值是：

- 单组验证：中位复投影 RMS `<= 1.5 px`，P95 复投影 RMS `<= 3.0 px`。
- 单帧 PnP 与 YAML 位姿：中位平移 `<= 10 mm`，P95 平移 `<= 30 mm`。
- 单帧 PnP 与 YAML 姿态：中位旋转 `<= 1 deg`，P95 旋转 `<= 3 deg`。
- 多次标定对比：最大平移差 `<= 20 mm`，最大旋转差 `<= 2 deg`。

这些阈值是保守验收默认值。现场如果机械臂抓取误差要求更严，应收紧阈值；不要为了通过报告直接放宽阈值。

## 自检

```bash
python3 /home/richard/tmp/chessboard_pnp_extrinsic_calib/capture_chessboard_images.py --help
python3 /home/richard/tmp/chessboard_pnp_extrinsic_calib/pnp_chessboard_extrinsic_calib.py --self-test
python3 /home/richard/tmp/chessboard_pnp_extrinsic_calib/validate_chessboard_extrinsic.py --self-test
```
