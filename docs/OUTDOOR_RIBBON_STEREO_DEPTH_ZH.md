# 户外彩带导航：双目版与深度版

## 传感器选择

本实现把机器狗头部 RGB 相机作为主相机，把 Orin 上的 Orbbec Gemini
336L 作为辅助相机。现场快照表明两者都朝前且视场有重叠。Intel D405
当前被机身结构遮挡，不接入这两套导航链路。

两套模式共用红色彩带分割、2.5D 地形图、激光雷达避障、Nav2 和急停，
只替换彩带的度量测距方法：

| 模式 | 输入 | 测距方法 | 户外特性 |
|---|---|---|---|
| `stereo` | 头部 RGB + Orbbec RGB | 一般极线约束、稀疏匹配、三角化 | 不依赖红外深度，但依赖纹理、曝光和精确同步 |
| `depth` | 头部 RGB + Orbbec depth | 深度点重投影到头部图像 | 近距离精度较稳，但强日光可能使主动红外深度失效 |

任何模式失去内参、外参、同步帧或足够匹配时都会发布
`/red_boundary/range_valid=false`。循线器随后发布零速度，不会回退到 4 cm
彩带宽度或固定 0.8 m 高度的单目估距。

## 必须完成的标定

“两相机高度约差 5 cm”只能初始化平移，不能直接用于导航。还必须标定：

1. 头部相机内参和畸变，发布 `/front_camera/camera_info`。
2. Orbbec 彩色、深度相机内参和二者内部外参。
3. Orbbec 光学坐标系到头部相机光学坐标系的完整 6DoF 外参。
4. 头部光学坐标系到 `base_footprint` 的完整 6DoF 外参。
5. 两路时间戳。默认最大差值是 80 ms，户外移动时建议控制在 20 ms 内。

建议用大尺寸 ChArUco 标定板同时覆盖两个相机的公共视场，并在
0.5-8 m 范围、不同俯仰角采集。将标定外参发布到 TF 后，才允许设置
`extrinsics_verified:=true`。

## Orbbec 驱动

Orin 当前能识别 Gemini 336L（USB ID `2bc5:0807`），但默认导航服务中还
没有深度话题。安装并启动 ROS 2 驱动：

```bash
sudo apt install ros-humble-orbbec-camera ros-humble-orbbec-camera-msgs
source /opt/ros/humble/setup.bash
ros2 launch orbbec_camera gemini_330_series.launch.py \
  enable_color:=true enable_depth:=true enable_sync_host_time:=true \
  color_width:=640 color_height:=480 color_fps:=10 \
  depth_width:=848 depth_height:=480 depth_fps:=10
```

驱动版本的 launch 文件名可能不同，可先执行：

```bash
ros2 pkg prefix orbbec_camera
find /opt/ros/humble/share/orbbec_camera/launch -maxdepth 1 -type f
ros2 topic list | grep -E 'camera/(color|depth)'
```

默认期望话题：

```text
/camera/color/image_raw
/camera/color/camera_info
/camera/depth/image_raw
/camera/depth/camera_info
```

## 启动双目版

先只做感知和干运行，`motion_enabled` 保持 `false`：

```bash
cd /home/nvidia/m1_terrain_calibration_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch fastlio_terrain_navigation \
  orin_ribbon_stereo_navigation.launch.py \
  extrinsics_verified:=true \
  motion_enabled:=false
```

## 启动深度版

```bash
cd /home/nvidia/m1_terrain_calibration_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch fastlio_terrain_navigation \
  orin_ribbon_depth_navigation.launch.py \
  extrinsics_verified:=true \
  motion_enabled:=false
```

若 Orbbec 驱动发布了不同话题，可在命令后覆盖
`secondary_image_topic`、`secondary_camera_info_topic`、
`depth_image_topic` 和 `depth_camera_info_topic`。

## 验收

```bash
ros2 topic echo --once /red_boundary/range_status
ros2 topic hz /red_boundary/ranged_boundary_cloud
ros2 topic echo /red_boundary/range_valid
ros2 topic hz /red_boundary/range_debug_image
```

RViz 中添加：

- `PointCloud2`: `/red_boundary/ranged_boundary_cloud`
- `Image`: `/red_boundary/range_debug_image`
- `OccupancyGrid`: `/terrain_map/ribbon_mask`
- `Path`: `/red_boundary/planned_path`

只有以下条件同时满足，才可在空旷封闭场地把 `motion_enabled` 改为
`true`：两条彩带都有稳定点云；点云与雷达地图重合；双目重投影误差不高于
2 px；深度版没有把彩带后的墙面当作彩带；雷达 2 m 停车和物理急停均已
单独验证。

## 取舍

户外优先尝试 `stereo`，因为强光会降低 Gemini 主动红外深度的有效距离；
阴影、夜间和近距离低纹理区优先尝试 `depth`。工程上可同时运行两套感知做
监控，但当前控制链路刻意要求一次只选择一种测距源，避免一套失效时另一套
未经确认地接管。
