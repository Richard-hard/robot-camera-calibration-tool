# AprilTag TF 外参粗标定复现脚本

脚本位置：

```bash
/home/wheeltec/tools/apriltag_tf_camera_extrinsic_calib.py
```

控制机侧 SSH 包装脚本：

```bash
/home/richard/tmp/apriltag_tf_camera_extrinsic_calib/run_remote_apriltag_tf_camera_extrinsic_calib.sh
```

本地维护源：

```bash
/home/richard/tmp/apriltag_tf_camera_extrinsic_calib/apriltag_tf_camera_extrinsic_calib.py
```

目标：

- 固定采集 `camera_color_optical_frame -> tag36h11:0`
- 固定使用 `36h11`、标签 `id=0`
- 固定假设标签竖直贴在前方玻璃/墙面
- 固定从多帧 `/tf` 求平均
- 最后直接打印：
  - `base_link -> camera_color_optical_frame`
  - `base_link -> camera_link`
  - 相机在 `base_link` 下的位置

## 现场默认值

脚本内部默认使用当前这台机器人 `192.168.2.41` 的现场参数：

- `base_frame`: `base_link`
- `camera_link`: `camera_link`
- `camera_color_frame`: `camera_color_frame`
- `camera_color_optical_frame`: `camera_color_optical_frame`
- 标签 TF：`camera_color_optical_frame -> tag36h11:0`
- 标签中心粗测：`[0.95, -0.01, 0.31] m`
- AprilTag 参数文件：
  `/home/wheeltec/dpsk_ros2/src/apriltag_ros/cfg/tags_36h11.yaml`
- 对照棋盘标定文件：
  `/home/wheeltec/tools/output/chessboard_extrinsic_result.yaml`

默认会自动尝试启动：

- `image_proc/rectify_node`
- `apriltag_ros/apriltag_node`

不会自动启动 Gemini 相机。相机必须先在机器人上运行。

Python 主脚本是在机器人本机执行的，本身不处理机器人 IP。
如果你是在控制机上操作多台机器人，使用上面的 SSH 包装脚本，并只改 `ROBOT_HOST` 或 `--robot-host`。

## 运行环境

先切到机器人现场已经验证过的 ROS 环境：

```bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=8
export ROS_LOCALHOST_ONLY=0
unset CYCLONEDDS_URI
source /opt/ros/humble/setup.bash
source /home/wheeltec/dpsk_ros2/install/setup.bash
```

## 控制机侧按 IP 复现

如果你是在控制机上通过 SSH 操作，推荐直接运行：

```bash
/home/richard/tmp/apriltag_tf_camera_extrinsic_calib/run_remote_apriltag_tf_camera_extrinsic_calib.sh \
  --robot-host wheeltec@192.168.2.41
```

或者：

```bash
ROBOT_HOST=wheeltec@192.168.2.41 \
/home/richard/tmp/apriltag_tf_camera_extrinsic_calib/run_remote_apriltag_tf_camera_extrinsic_calib.sh
```

如果是另一台机器人，只需要把 `wheeltec@192.168.2.41` 改成对应机器人 IP，例如：

```bash
/home/richard/tmp/apriltag_tf_camera_extrinsic_calib/run_remote_apriltag_tf_camera_extrinsic_calib.sh \
  --robot-host wheeltec@192.168.2.45
```

如果另一台机器人的 ROS 域不同，也一起改掉：

```bash
/home/richard/tmp/apriltag_tf_camera_extrinsic_calib/run_remote_apriltag_tf_camera_extrinsic_calib.sh \
  --robot-host wheeltec@192.168.2.45 \
  --ros-domain-id 0
```

如果要把参数继续透传给远端 Python 脚本，在 wrapper 参数后面加 `--`：

```bash
/home/richard/tmp/apriltag_tf_camera_extrinsic_calib/run_remote_apriltag_tf_camera_extrinsic_calib.sh \
  --robot-host wheeltec@192.168.2.41 \
  -- \
  --no-start-rectify \
  --no-start-apriltag
```

## 启动相机

如果 `ros2 launch astra_camera ...` 报 `Package 'astra_camera' not found`，再额外 source 机器人上真实存在的相机工作区，例如：

```bash
source /home/wheeltec/orbbec_ws/install/setup.bash
```

或：

```bash
source /home/wheeltec/ascam_ros2_ws/install/setup.bash
```

然后启动相机：

```bash
ros2 launch astra_camera gemini.launch.xml \
  enable_color:=true \
  enable_depth:=true \
  depth_registration:=true
```

## 一键运行

直接运行默认参数：

```bash
python3 /home/wheeltec/tools/apriltag_tf_camera_extrinsic_calib.py
```

脚本会：

1. 检查是否已经有 `rectify_node` / `apriltag_node`
2. 如果没有，就自动拉起
3. 采 40 帧 `camera_color_optical_frame -> tag36h11:0`
4. 计算平均值和抖动
5. 在“标签竖直贴墙”的候选姿态里，选出和现有棋盘外参最接近的一组
6. 打印 `camera_link` 和 `camera_color_optical_frame` 在 `base_link` 下的位置
7. 把完整结果写到：

```bash
/home/wheeltec/tools/output/apriltag_tf_camera_extrinsic_result.json
```

## 常用覆盖参数

如果标签中心粗测值变了，只改这一项：

```bash
python3 /home/wheeltec/tools/apriltag_tf_camera_extrinsic_calib.py \
  --tag-center-in-base 0.95 -0.01 0.31
```

如果你已经手工启动了 `rectify_node` 和 `apriltag_node`：

```bash
python3 /home/wheeltec/tools/apriltag_tf_camera_extrinsic_calib.py \
  --no-start-rectify \
  --no-start-apriltag
```

如果要保留脚本自动拉起的两个节点，不在退出时关闭：

```bash
python3 /home/wheeltec/tools/apriltag_tf_camera_extrinsic_calib.py \
  --keep-started-processes
```

如果标签中心或 frame 名改了，可以继续覆盖：

```bash
python3 /home/wheeltec/tools/apriltag_tf_camera_extrinsic_calib.py \
  --base-frame base_link \
  --camera-link-frame camera_link \
  --camera-color-frame camera_color_frame \
  --camera-optical-frame camera_color_optical_frame \
  --tag-parent-frame camera_color_optical_frame \
  --tag-child-frame tag36h11:0
```

## 输出怎么看

脚本最后会直接打印：

- `camera_color_optical_frame in base_link`
- `camera_link in base_link`
- `camera position in base_link`

如果你只关心“相机安装位置”，看：

```text
camera_link xyz = [...]
```

## 对照验证

脚本会默认读取：

```bash
/home/wheeltec/tools/output/chessboard_extrinsic_result.yaml
```

并输出 AprilTag 结果和棋盘正式结果的差异：

- 平移误差 `translation_error_m`
- 旋转误差 `rotation_error_deg`

当前这条链路的定位是：

- AprilTag 结果用于快速复现和粗验证
- 棋盘结果仍然是当前正式标定参考
- 如果换机器人，至少要重新确认：机器人 IP、`ROS_DOMAIN_ID`、标签中心粗测值、相机相关 frame 名和 AprilTag 参数文件路径

## 自检

```bash
python3 /home/wheeltec/tools/apriltag_tf_camera_extrinsic_calib.py --self-test
```
