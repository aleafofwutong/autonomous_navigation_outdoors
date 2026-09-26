# M1 雷达与相机本机接收

本机通过 NX 上的 Zenoh 路由器只读接收 ROS 2 传感器数据。该链路不会启动
导航、调用 SDK 或发布运动命令。

## 一次性连接检查

```bash
cd /home/aleafofwutong/nav/ATEC-mapping_navigation
./scripts/start_m1_remote_sensors.sh --check
```

默认检查 C++ 网关输出的以下六路优化数据：

- `/remote/front_lidar`、`/remote/rear_lidar`
- `/remote/front_lidar/imu`、`/remote/rear_lidar/imu`
- `/remote/front_camera/image_compressed`
- `/remote/rear_camera/image_compressed`

需要诊断厂商原始满带宽话题时使用：

```bash
./scripts/start_m1_remote_sensors.sh --check-raw
```

## 打开已配置终端

```bash
./scripts/start_m1_remote_sensors.sh
```

脚本检查数据后进入一个已设置 `ROS_DOMAIN_ID=24`、`rmw_zenoh_cpp` 和
NX Zenoh 地址的子终端。可在其中运行：

```bash
ros2 topic list
ros2 topic echo /remote/front_camera/image_compressed --once --field format
ros2 topic echo /remote/front_lidar --once --field fields
rviz2
```

也可以让脚本直接启动 ROS 程序：

```bash
./scripts/start_m1_remote_sensors.sh -- rviz2
```

已有终端可直接加载环境：

```bash
source scripts/setup_m1_remote_sensors.bash
```

优化点云由 NX 上的 C++ 网关先进行 10 cm 体素降采样、范围裁剪并限制为
3 Hz；相机保持 JPEG，不进行重复编码。不要同时订阅 `/front_camera/image` 和
`/rear_camera/image`，否则两路未压缩 RGB 会显著增加无线带宽。

脚本使用关闭 Zenoh 传输层时间戳检查的只读客户端配置，以允许机器人和本机
刚开机时存在墙钟偏差；这不会修改 ROS 消息中的传感器时间戳。若检查输出的
`front_lidar stamp_age` 绝对值超过 0.5 秒，数据可以接收，但在进行 RViz TF、
录包回放或多传感器融合前必须同步本机与 NX 的系统时钟。后雷达本身缺失
GPRMC 绝对时间的问题仍需由时间对齐节点处理。
