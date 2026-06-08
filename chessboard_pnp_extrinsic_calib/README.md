# 固定尺寸棋盘 PnP 外参标定

脚本位置：

```bash
/home/richard/tmp/chessboard_pnp_extrinsic_calib/pnp_chessboard_extrinsic_calib.py
```

## 结论

固定 `9x6` 内角点、`25 mm` 边长的棋盘，可以直接从图像计算相机和棋盘之间的相对位姿：

```text
chessboard -> camera
camera -> chessboard
```

这不要求棋盘摆在 `base_link` 的特定位置，只要求采样过程中棋盘不要移动。

但如果要给机器人程序使用 `base_link -> camera` 外参，还必须知道棋盘相对 `base_link` 的位姿：

```text
T_base_camera = T_base_board * inverse(T_camera_board)
```

图像和固定棋盘尺寸只能求出 `T_camera_board`，不能凭空求出 `T_base_board`。

## 固定参数

脚本内部固定：

- RGB topic：`/camera/color/image_raw`
- CameraInfo topic：`/camera/color/camera_info`
- 棋盘：`9 x 6` 内角点
- 格子边长：`0.025 m`
- OpenCV 角点顺序映射：`rotate180`
- 采样参数：`20` 帧、`0.25 s` 间隔、`30 s` 超时
- 最小棋盘面积：`1000 px^2`
- 单帧最大 PnP RMS：`1.5 px`
- 相机必须位于棋盘 `+z` 一侧：`positive`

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

## 任意摆放棋盘

默认命令不需要输入棋盘在 `base_link` 下的位置：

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

如果要沿用历史默认摆位：

```bash
python3 /home/richard/tmp/chessboard_pnp_extrinsic_calib/pnp_chessboard_extrinsic_calib.py \
--use-default-base-board-pose
```

历史默认值为：

```text
base_link -> chessboard xyz=[1.20, 0.0, -0.02], rpy=[0, 0, 0]
```

## 结果检查

优先检查：

1. `output/debug/*_corners.jpg` 中角点编号是否稳定。
2. `output/debug/*_projection.jpg` 中绿色投影点是否贴合红色检测点。
3. `quality.median_final_rms_px` 是否低于现场可接受阈值。
4. 如果使用 `base_link` 外参，确认 `--base-to-board-xyz/--base-to-board-rpy` 是否量准。

## 自检

```bash
python3 /home/richard/tmp/chessboard_pnp_extrinsic_calib/pnp_chessboard_extrinsic_calib.py --self-test
```
