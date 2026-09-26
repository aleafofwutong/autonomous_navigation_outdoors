# M1 实机 ROS 2 节点与操作说明

本文说明当前部署在 M1 机器狗与 Orin 上的雷达、相机、运动控制、自主导航和彩带分割节点。验证日期为 2026-09-19。完整接口表见
[REAL_ROBOT_ROS_NODES.md](REAL_ROBOT_ROS_NODES.md)。

## 1. 系统拓扑

```text
机器狗机身
  雷达 /rslidar_sdk/rslidar_sdk_node
  相机 /robot_camera -> 解码 /image_decode
  位姿 /robot_tf
            |
            | ROS 2 / rmw_zenoh
            v
Orin
  点云注册 -> 2.5D 高程图 -> Nav2 -> 探索目标
                                 |
                                 v
  速度平滑 -> 安全门控 -> 地形策略 -> SDK Move() -> 机身
            ^
            |
  网页只控制开始/停止和急停，不直接发布速度
```

运行环境：ROS 2 Humble，`ROS_DOMAIN_ID=24`，`rmw_zenoh_cpp`。Orin 工作空间为
`/home/nvidia/m1_terrain_calibration_ws`。

## 2. 五类关键节点

### 2.1 雷达发布节点

- 节点：`/rslidar_sdk/rslidar_sdk_node`
- 所属：机器狗机身平台，不是本仓库进程
- 前雷达：`/front_lidar`
- 后雷达：`/rear_lidar`
- 消息：`sensor_msgs/msg/PointCloud2`
- 实测字段：`x, y, z, intensity, ring, timestamp`
- IMU：`/front_lidar/imu`、`/rear_lidar/imu`

两个雷达均在线。当前高程建图只使用前雷达；后雷达源时间戳尚未与里程计时钟完成验证，因此不能直接融合。

### 2.2 相机发布与解码节点

- 传输节点：`/robot_camera`
- 前相机压缩图：`/front_camera/image_compressed`
- 后相机压缩图：`/rear_camera/image_compressed`
- 压缩格式：JPEG，消息为 `sensor_msgs/msg/CompressedImage`
- 解码节点：`/image_decode`
- 前相机 RGB：`/front_camera/image`
- 后相机 RGB：`/rear_camera/image`
- 解码格式：`rgb8`，消息为 `sensor_msgs/msg/Image`

这两个节点也属于机器狗机身平台，通过网络出现在 Orin 的 ROS 图中。当前没有
`/front_camera/camera_info`。地图模式会筛选长条形红色连通域，利用已知 4 cm
彩带宽度和备用视场角估算距离，并写入 `/terrain_map/ribbon_costmap`。紧凑的红色
指示灯会按跨度和长宽比剔除；该语义地图不会解除视觉循路所需的相机内外参安全门。

### 2.3 运动控制节点

运动命令链如下：

```text
/controller_server (MPPI)
  -> /cmd_vel_nav                     SI 单位速度
  -> /velocity_smoother
  -> /navigation/dry_run/cmd_vel      SI 单位限速后速度
  -> /navigation_command_gate         默认关闭，0.30 s 看门狗
  -> /terrain_strategy/cmd_move_norm  SDK 归一化速度
  -> /terrain_strategy_switcher
  -> Genisom HighLevel SDK Move()
```

关键节点：

| 节点 | 作用 | 源码/来源 |
| --- | --- | --- |
| `/navigation_command_gate` | 把 Nav2 的 SI 速度限幅并转换为 SDK 归一化速度；关闭或超时时发布零 | `src/fastlio_terrain_navigation/fastlio_terrain_navigation/navigation_command_gate.py` |
| `/terrain_strategy_switcher` | 唯一允许调用实机 `Move()` 的节点；检查控制权、姿态、地形、急停和数据新鲜度 | `deploy/orin/m1_terrain_strategy_switcher/` |
| `/m1_navigation_monitor_web` | 网页开始/停止导航和单向急停；不发布速度 | `deploy/orin/m1_terrain_teleop_web/` |

门控最大归一化输出为前进 `0.25`、横移 `0.25`、转向 `0.35`；换算参考值分别为
`0.65 m/s`、`0.20 m/s` 和 `1.20 rad/s`。

### 2.4 自主导航节点

| 节点 | 作用 | 主要接口 |
| --- | --- | --- |
| `/orin_front_lidar_registration` | 使用最近的 6DoF 里程计和雷达外参注册前雷达点云 | `/front_lidar` + `/odom/current_pose` -> `/navigation/front_cloud_registered` |
| `/terrain_mapper` | 生成高程、坡度、起伏度、台阶、悬空、悬崖和综合代价 | `/terrain_map/*`、`/terrain_map/costmap` |
| `/planner_server` | Smac 2D、Theta*、NavFn 全局规划 | Nav2 规划服务/动作 |
| `/controller_server` | MPPI 局部跟踪，配置有 DWB 备用控制器 | `/cmd_vel_nav` |
| `/velocity_smoother` | 速度、加速度约束 | `/navigation/dry_run/cmd_vel` |
| `/bt_navigator` | 执行 `NavigateToPose` 行为树 | `/navigate_to_pose` |
| `/terrain_explorer` | 从已知可通行区域选择安全的前沿探索点 | `/terrain_explorer/set_enabled` |
| `/terrain_path_projector` | 把二维路径投影到高程层，供 RViz 显示三维路径 | 三维路径话题 |

探索终点位于已知区域内侧 `0.60 m`，要求至少 `0.35 m` 障碍净距；前沿连通性预筛使用 `0.10 m` 路径净距，Nav2 再按膨胀后的完整机身外廓逐周期碰撞检查，避免重复施加机身半径。规划不会把未知栅格当作可通行区域。

### 2.5 彩带分割节点

- 分割/跟踪节点：`/red_boundary_follower`
- 源码：`src/fastlio_terrain_navigation/fastlio_terrain_navigation/red_boundary_follower.py`
- 代价融合节点：`/ribbon_costmap_fuser`
- 源码：`src/fastlio_terrain_navigation/fastlio_terrain_navigation/ribbon_costmap_fuser.py`

输入：

```text
/front_camera/image        sensor_msgs/msg/Image
/front_camera/camera_info  sensor_msgs/msg/CameraInfo
/front_lidar               sensor_msgs/msg/PointCloud2
/terrain_map/costmap       nav_msgs/msg/OccupancyGrid
```

输出：

```text
/red_boundary/mask             二值分割图
/red_boundary/debug_image      分割诊断图
/red_boundary/annotated_image  RGB 彩带边界与规划路径叠加图
/red_boundary/boundary_cloud   RViz 米制边界点云
/red_boundary/status           当前状态/拒绝原因
/red_boundary/tracking_valid   完整安全条件是否成立
/terrain_map/ribbon_costmap    融合彩带边界后的代价地图
```

算法采用传统视觉：OpenCV HSV 两段红色阈值、形态学清理、几何线段/簇过滤、左右边界拟合和机身预测 footprint 越界检查。雷达独立执行前方障碍检查。任一相机、雷达、急停心跳或几何标定无效时输出零速度。

彩带节点已加入开机服务的地图链路。Nav2 和自主探索读取
`/terrain_map/ribbon_costmap`，但 `/red_boundary_follower` 的运动输出保持关闭。
相机内参和头部相机外参完成标定前，严格双边界视觉循路仍保持 fail-closed。

## 3. 推荐启动方式

整个实机栈由 systemd 统一管理，避免重复节点和多个速度发布者：

```bash
sudo systemctl start m1-autonomy-stack.service
sudo systemctl stop m1-autonomy-stack.service
sudo systemctl status m1-autonomy-stack.service
sudo journalctl -u m1-autonomy-stack.service -f
```

开机服务调用：

```text
/home/nvidia/m1_terrain_calibration_ws/deploy/orin/start_m1_autonomy_stack.sh
```

它会启动地形监控、策略节点、`orin_exploration_preview.launch.py` 和网页节点。服务启动后仍保持：探索关闭、命令门控关闭、策略未武装，不会自动运动。

真机室内启动配置会在融合前排除雷达原点上方 `1.2 m` 以外的点，避免约
`2.7 m` 高的天花板与地面落入相同 2.5D 栅格后把整片地面误判为
`overhang`。低于该高度的墙面、横梁和悬空障碍仍参与代价计算。
X30 近地盲区仅在其被高度一致的实测地面包围时，以 `0.8 m` 半径做封闭
插值；该处理不会向开放的未知区域扩张地图。若未知区域仍存在但暂时没有
满足安全距离的平移前沿，探索器最多执行 4 次、每次 90 度的 Nav2 原地
扫描。发现可达前沿后立即恢复平移规划，4 次后仍无安全前沿则停止尝试，
不会无限原地旋转。
原地扫描不会再被前沿终点的附加净距检查提前取消，并设有 20 秒独立超时；
普通前沿目标连续 3 次安全检查不通过才会取消，避免单帧点云抖动中断导航。

体素降采样后还会执行随距离增大搜索半径的离群点过滤：默认要求 2 个真实
邻点，半径为 `0.10 + 0.015 * 距离` 米。这样既过滤孤立多径回波，也不会像
固定半径那样大量删除远距离稀疏扫描线。失败的探索目标只冷却 45 秒，不会
被永久封死，也不会计入“无前沿”完成确认；完成状态每 10 秒按真实可达前沿
重检，单纯的已知栅格数量波动不会触发完成/恢复振荡。

悬空层采用时序证据，不再永久保存每格的历史最高/最低极值。垂直跨度需要
连续点云支持才会标为致命代价，证据在后续扫描中逐步衰减；稳定墙体会持续
刷新，姿态/时间同步误差造成的一次性墙面拖影则会自动清除。

网页地址：`http://100.68.24.27:8081/`。

不要在 systemd 服务运行时手动再启动同一套 launch。需要单独调试时，先停止服务；只读检查无需停止。

## 4. 只读检查命令

每个新终端先执行：

```bash
source /opt/ros/humble/setup.bash
source /home/nvidia/m1_terrain_calibration_ws/install/setup.bash
export ROS_DOMAIN_ID=24
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ZENOH_SESSION_CONFIG_URI=/home/nvidia/m1_terrain_calibration_ws/config/zenoh_session.json5
```

检查传感器和格式：

```bash
ros2 node info /rslidar_sdk/rslidar_sdk_node
ros2 topic echo /front_lidar --once --field fields
ros2 node info /robot_camera
ros2 node info /image_decode
ros2 topic echo /front_camera/image --once --field encoding
```

检查导航仍未输出到实机：

```bash
ros2 topic echo /navigation/command_gate/enabled --once
ros2 topic echo /terrain_explorer/status --once
ros2 topic echo /terrain_strategy/state --once
ros2 topic info /terrain_strategy/cmd_move_norm -v
```

安全状态应为：门控 `false`、探索 `disabled`、策略 `armed=false` 且 `DISARMED`。速度话题应只有
`/navigation_command_gate` 一个发布者，`/terrain_strategy_switcher` 一个订阅者。

## 5. 当前验证结果

- `m1-autonomy-stack.service`：`active`、`enabled`
- `LimitMEMLOCK`：4 GiB，已解决 rmw_zenoh SHM 初始化 `ENOMEM`
- 前后雷达和前后相机话题：均能在 Orin ROS 图中发现
- `/terrain_map/costmap`：持续发布，400 x 400，0.10 m/格，范围 `[-20, 20) m`
- 当前机器人位置约 `(-14.38, -0.43, 0.29) m`，在代价地图范围内
- 日志中的 costmap 越界只发生在首张地图生成前，之后没有持续出现
- 自主运动：未启动；当前仍为 fail-closed

## 6. 尚需现场完成

1. 标定前相机内参并发布 `/front_camera/camera_info`。
2. 标定头部相机相对 `base_link` 的 6DoF 外参。
3. 静止状态下检查 RGB 彩带边界、米制边界点云和雷达点云对齐。
4. 通过上述检查后，才能把彩带分割/融合节点加入实机启动服务。
5. 首次自主导航必须有现场急停人员，并先在宽阔、无坡道环境做低速短时验证。

## 7. 手动建图与点对点导航

网页现在提供三个运行状态：

- **手动建图**：探索器、策略武装和速度门控均关闭。2.5D 地图仍持续更新，现场人员可使用机器狗手柄或官方 APP 移动。
- **点对点导航**：探索器保持关闭；系统获取 SDK 控制并打开 Nav2 速度链，收到 RViz `Nav2 Goal` 后才运动。
- **自主探索**：探索器自行选择前沿目标并发送 `NavigateToPose`。

服务启动后的默认状态始终是手动建图，不会自动运动。网页地址为
`http://192.168.25.210:8081/`，网线备用地址为
`http://192.168.168.10:8081/`。

### 新建实时地图

先在网页点击“停止导航 / 手动建图”，确认速度门关闭、策略为
`DISARMED`，再清空旧地图：

```bash
ros2 service call /terrain_mapper/reset std_srvs/srv/Trigger '{}'
```

随后使用现场手柄或官方 APP 缓慢移动机器狗。建图输入与检查：

```bash
ros2 topic hz /front_lidar
ros2 topic hz /odom/current_pose
ros2 topic echo /terrain_map/costmap --once \
  --qos-durability transient_local --qos-reliability reliable --field info
```

地图存在于 `terrain_mapper` 进程内存中，服务重启后清空。需要保留一次建图结果时，只录制必要话题并设置时长：

```bash
timeout 300 ros2 bag record -o m1_manual_map \
  /odom/current_pose \
  /terrain_map/costmap \
  /terrain_map/elevation \
  /terrain_map/slope \
  /terrain_map/roughness \
  /terrain_map/step \
  /terrain_map/overhang \
  /terrain_map/cliff
```

### 点对点导航

1. 保持现场急停人员就位，在网页点击“启用点对点导航”。
2. 等待当前模式显示“点对点导航”、控制状态显示 `RUNNING`、实机速度门显示“已连接实机”。此时没有目标，速度仍为零。
3. 在 RViz 使用 `Nav2 Goal` 向 `odom` 坐标系发送目标。
4. 完成或需要中止时点击“停止导航 / 手动建图”。停止流程首先关闭速度门，然后取消全部 `NavigateToPose` 目标，最后解除策略武装并释放 SDK 控制。

命令行目标示例仅用于现场监护测试；`x`、`y` 是 `odom` 中的目标坐标：

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: odom}, pose: {position: {x: 1.0, y: 0.0}, orientation: {w: 1.0}}}}" \
  --feedback
```

不要在地图未知区、障碍膨胀区或地图边界外发送目标。点对点模式不会自动选择目标，也不会启动前沿探索。
