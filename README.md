# 户外四足机器人自主导航

基于 ROS 2 Humble 的四足机器人感知、2.5D 地形建图与自主导航工作区。系统接入 FAST-LIO 三维点云和 6DoF 里程计，构建高程、坡度、起伏度、悬崖/悬空及语义边界图层，并通过 Nav2、相机红色彩带识别和前向雷达安全门完成未知区域探索与局部避障。

> 当前仓库同时包含仿真与实机部署代码。实机运动前必须核对传感器外参、速度限制和急停链路；网页急停不能替代物理急停。

## 仿真演示

下图展示彩带道路的直道、90 度弯道和约 14 度坡道仿真。点击图片播放完整 MP4 视频（2.6 MB，约 137 秒）。

[![Gazebo 彩带道路自主导航仿真](docs/media/gazebo_ribbon_exploration-preview.png)](docs/media/gazebo_ribbon_exploration.mp4)

[直接播放/下载仿真视频](docs/media/gazebo_ribbon_exploration.mp4)

## 主要能力

- FAST-LIO 点云与三维位姿输入，保留 `PointCloud2` 的强度、ring、时间戳等语义字段。
- `grid_map` 2.5D 地图：高程、坡度、起伏度、可通行性、障碍、悬崖/悬空和彩带语义图层。
- 35 度最大坡度、0.35 m 最大台阶等几何约束，可配置安全腐蚀距离与窄桥居中代价。
- C++ 高频局部地形图和 Python 策略层组合，兼顾吞吐量与算法迭代效率。
- Surface-constrained 3D A*、Smac 2D、Theta*、NavFn 全局规划选择。
- MPPI 优先的局部控制，并提供 DWB/RPP 备选和运行时参数调节。
- 相机红色彩带与前雷达融合：道路边界、视觉中心线、障碍停车和旋转恢复。
- 未知区域 frontier 探索，目标在已知安全区域内缩，避免贴着未知边界规划。
- RViz 展示原始/滤波/降采样点云、2.5D 图层、机器人姿态及三维路径。
- 网页端显示相机、地图、位姿、状态和按需点云，并提供开始/停止探索与锁存急停。

## 系统结构

```text
FAST-LIO /cloud_registered + /Odometry
                 |
                 v
      C++ 点云网关与局部地形图
                 |
                 v
  2.5D grid_map + 可通行代价图 <--- 相机彩带语义
                 |
        frontier / Nav2 goal
                 |
       全局规划 + MPPI/DWB/RPP
                 |
        彩带/雷达安全门 + 急停
                 |
              /cmd_vel
```

仿真与真机使用独立 ROS 域和独立速度门。Gazebo 命令不会转发到实机，真机控制也不会通过前端模式切换进入仿真域。

## 环境与依赖

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Classic、Nav2、RViz2
- Python 3、OpenCV、NumPy、SciPy
- `grid_map` ROS 2 Humble 包

安装项目需要的 `grid_map` overlay：

```bash
cd ~/nav/ATEC-mapping_navigation
./scripts/install_grid_map_overlay.sh
```

常用 ROS 依赖：

```bash
sudo apt-get update
sudo apt-get install --no-install-recommends \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-nav2-mppi-controller ros-humble-nav2-dwb-controller \
  ros-humble-nav2-regulated-pure-pursuit-controller \
  ros-humble-nav2-smac-planner ros-humble-nav2-theta-star-planner \
  ros-humble-grid-map-ros ros-humble-grid-map-msgs \
  ros-humble-grid-map-rviz-plugin ros-humble-gazebo-ros-pkgs
```

## 获取与构建

```bash
git clone --recurse-submodules \
  https://github.com/aleafofwutong/autonomous_navigation_outdoors.git
cd autonomous_navigation_outdoors

source /opt/ros/humble/setup.bash
source scripts/setup_grid_map_overlay.bash
colcon build --symlink-install --parallel-workers 2
source install/setup.bash
```

首次使用仿真网页时创建隔离环境：

```bash
/usr/bin/python3 -m venv --system-site-packages /tmp/m1-sim-web-py310
/tmp/m1-sim-web-py310/bin/python -m pip install \
  -r deploy/orin/m1_terrain_teleop_web/requirements-teleop.txt
```

## 一键启动仿真

```bash
cd ~/nav/autonomous_navigation_outdoors
source /opt/ros/humble/setup.bash
source scripts/setup_grid_map_overlay.bash
source install/setup.bash

ROS_DOMAIN_ID=92 ROS_LOCALHOST_ONLY=1 \
ros2 launch m1_terrain_teleop_web gazebo_web_exploration.launch.py \
  python_executable:=/tmp/m1-sim-web-py310/bin/python \
  gui:=false rviz:=false
```

浏览器打开 <http://127.0.0.1:8082/>，点击“开始自主探索”。需要 Gazebo 或 RViz 窗口时分别改为 `gui:=true`、`rviz:=true`。

默认仿真场景包含两侧 4 cm 红色彩带、90 度弯道、坡道与上层平台。仿真点云包含可配置随机噪声，用于验证滤波、降采样、地形估计和安全门的稳定性。

更完整的仿真说明见 [docs/SIM_WEB_EXPLORATION_ZH.md](docs/SIM_WEB_EXPLORATION_ZH.md)。

## 核心话题

| 功能 | 默认接口 |
| --- | --- |
| FAST-LIO 点云 | `/cloud_registered` |
| FAST-LIO 里程计 | `/Odometry` |
| 滤波/降采样点云 | `/terrain_map/downsampled_cloud` |
| 2.5D 高程图 | `/terrain_map/elevation` |
| 导航代价图 | `/terrain_map/costmap` |
| 相机彩带标注 | `/red_boundary/annotated_image` |
| 三维地形里程计 | `/terrain/odometry_3d` |
| Nav2 目标 | `/navigate_to_pose` |
| 安全门输出 | `/cmd_vel` |

## 实机部署

实机节点、话题、服务和启动顺序见：

- [实机节点与操作说明](docs/REAL_ROBOT_NODE_GUIDE_ZH.md)
- [完整 ROS 2 接口清单](docs/REAL_ROBOT_ROS_NODES.md)
- [相机/雷达远程链路](docs/REMOTE_SENSOR_LINK_ZH.md)
- [双目与深度融合方案](docs/OUTDOOR_RIBBON_STEREO_DEPTH_ZH.md)
- [C++/Python 混合架构](docs/HYBRID_CPP_PYTHON_ARCHITECTURE_ZH.md)

实机默认应先以预览/不下发速度模式检查：时间同步、TF 树、点云方向、相机外参、彩带检测、2.5D 图层、急停和控制权。确认这些项目后，才允许使能运动输出。

## 验证

```bash
source /opt/ros/humble/setup.bash
source scripts/setup_grid_map_overlay.bash
source install/setup.bash

colcon test --packages-select \
  fastlio_terrain_navigation fastlio_terrain_navigation_cpp \
  m1_terrain_teleop_web
colcon test-result --verbose
```

运行时可检查：

```bash
ros2 topic hz /cloud_registered
ros2 topic hz /terrain_map/downsampled_cloud
ros2 topic echo /terrain_explorer/status --once
ros2 run tf2_ros tf2_echo map base_link
```

## 许可

项目自研包采用 Apache-2.0；第三方组件、模型和网格文件遵循各自许可证。
