# 固定版棋盘 PnP 外参标定

脚本位置：

```bash
/home/wheeltec/tools/pnp_chessboard_extrinsic_calib.py
```

目标：

- 固定使用 ROS 相机话题采集 RGB + CameraInfo
- 固定使用 `9x6`、`25 mm` 棋盘
- 固定使用“`base_link` 视角左上角为 `0`”的棋盘编号定义
- 只保留一个现场参数：**棋盘中心相对 `base_link` 的坐标**

## 固定写死的内容

脚本内部已经固定：

- RGB topic：`/camera/color/image_raw`
- CameraInfo topic：`/camera/color/camera_info`
- 棋盘：`9 x 6`
- 格子边长：`0.025 m`
- OpenCV 角点顺序映射：内部固定 `rotate180`
- 采样参数：`20` 帧、`0.25 s` 间隔、`30 s` 超时
- 最小棋盘面积：`1000 px^2`
- 单帧最大 PnP RMS：`1.5 px`
- 相机必须位于棋盘 `+z` 一侧：固定 `positive`

## 固定物理定义

- 棋盘原点：**棋盘中心**
- 棋盘平面：放在地面
- 棋盘 frame：与 `base_link` 地面坐标方向一致
- 棋盘 `+z`：朝上
- `0` 号角点：**从 `base_link` 视角看，左上角内角点**
- 编号顺序：先一行内从左到右，再从上到下

因此，现场只需要确认一件事：

- 棋盘中心相对 `base_link` 的 `(x, y, z)` 是否量准

默认中心坐标已经写成当前机器人的地面摆位：

```text
[1.20, 0.0, -0.02] m
```

## 运行

如果就在当前机器人 `192.168.2.41` 上跑，先使用现场已经确认可用的 ROS 环境：

```bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=8
export ROS_LOCALHOST_ONLY=0
unset CYCLONEDDS_URI
source /opt/ros/humble/setup.bash
source /home/wheeltec/dpsk_ros2/src/orbbec_ws/install/setup.bash
source /home/wheeltec/dpsk_ros2/install/setup.bash
```

直接使用默认摆位：

```bash
python3 /home/wheeltec/tools/pnp_chessboard_extrinsic_calib.py
```

如果棋盘中心不是默认值，只改这一项：

```bash
python3 /home/wheeltec/tools/pnp_chessboard_extrinsic_calib.py \
  --base-to-board-xyz X Y Z
```

## 结果检查

如果位置明显不符合现场实测，优先检查：

1. 棋盘中心 `(x, y, z)` 是否量错
2. 棋盘是否真的平放在地面
3. `output/debug/*_corners.jpg` 里 `0/8/45/53` 是否符合 `base_link` 视角左上角为 `0`
4. `output/debug/*_projection.jpg` 里绿色投影点是否贴合红色检测点

## 输出

默认输出：

```bash
/home/wheeltec/tools/output/chessboard_extrinsic_result.yaml
```

关键字段：

- `assumed_base_to_board`
- `estimated_camera_optical_in_base`
- `estimated_camera_link_in_base`
- `quality.median_final_rms_px`
- `per_sample`

## 自检

```bash
python3 /home/wheeltec/tools/pnp_chessboard_extrinsic_calib.py --self-test
```
