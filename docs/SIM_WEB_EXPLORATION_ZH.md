# Gazebo 自主探索网页

本机仿真网页：`http://127.0.0.1:8082/`。仿真进程使用独立
`ROS_DOMAIN_ID=92`、`ROS_LOCALHOST_ONLY=1`，网页仅监听回环地址；
不能通过切换按钮把一侧的速度/服务请求转发到另一侧。真机按钮打开
`http://100.68.24.27:8081/`，仅在 Orin 在线时可用。

## 启动

```bash
cd /home/aleafofwutong/nav/ATEC-mapping_navigation
source /opt/ros/humble/setup.bash
source scripts/setup_grid_map_overlay.bash
colcon build --symlink-install --packages-select \
  fastlio_terrain_navigation m1_terrain_strategy_switcher m1_terrain_teleop_web
source install/setup.bash

# 首次运行：用 ROS 的系统 Python 建立隔离的网页依赖环境。
/usr/bin/python3 -m venv --system-site-packages /tmp/m1-sim-web-py310
/tmp/m1-sim-web-py310/bin/python -m pip install \
  -r deploy/orin/m1_terrain_teleop_web/requirements-teleop.txt

ros2 launch m1_terrain_teleop_web gazebo_web_exploration.launch.py \
  python_executable:=/tmp/m1-sim-web-py310/bin/python gui:=false rviz:=false
```

默认地图是两侧 4 cm 红色彩带围成的道路，包含直道、90 度转弯、约 14 度
坡道和上层平台。初始状态为手动建图：探索器关闭、Nav2 速度门关闭。
点击“开始自主探索”后，相机识别的彩带边界写入 2.5D 代价图，雷达点云负责
高程、坡度、道路边沿与障碍判断；融合后的前沿目标由 Nav2 执行，Gazebo
机器狗接收经彩带/雷达安全门和网页启停门双重限幅的速度与角速度。
点击“停止导航 / 手动建图”会先关闭速度门并立即发布零速度，再取消
Nav2 目标并禁用探索器。急停仅锁存仿真门，重启仿真后才可恢复。

网页“头部相机”区以 1 Hz 显示 `/red_boundary/annotated_image`，包含检测到的
彩带边沿和视觉规划中心线。网页“三维点云”区可按需取一帧原始或滤波降采样点云，使用鼠标拖动旋转、
滚轮缩放；每次请求最多向浏览器发送 6,000 个 XYZ 点，状态推送不会附带
点云。RViz 与 Gazebo 可按需通过 `rviz:=true`、`gui:=true` 打开。

仿真点云默认带明显的独立随机扰动：建图输入 `/cloud_registered` 的横向
标准差为 0.06 m、高度标准差为 0.015 m；Gazebo 原生 `/gazebo/points`
的测距标准差为 0.08 m。前者在按雷达距离裁剪后才加噪，可在 RViz
对比 `/terrain_map/raw_cloud` 和 `/terrain_map/downsampled_cloud`。
运行中可用 `ros2 param set /gazebo_terrain_sensor noise_z_stddev 0.01`
等命令调节合成点云噪声；两个标准差都设为 `0.0` 即关闭。
在当前 0.08 m 的起伏度阈值下，高度噪声升至 0.03 m 会把局部平地
误判为致命障碍，可能导致 Nav2 起点不可规划。

检查：网页应显示 `simulation / STOPPED / 仿真速度门已关闭`；
手动点击后状态为 `RUNNING`，停止后恢复 `STOPPED`。本机 `/cmd_vel`
只由仿真门控发布，不应连接真机 ROS 域。
