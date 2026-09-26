# C++/Python 混合导航架构

项目保留两个独立 ROS 2 包，由同一个 `colcon` 工作空间联合构建：

- `fastlio_terrain_navigation`：Python，负责探索状态机、仿真、网页协调、
  地图策略和易于迭代的算法逻辑。
- `fastlio_terrain_navigation_cpp`：C++，负责大消息和高频传感器数据通路。

当前 C++ `sensor_gateway` 设计为在 NX 上执行：

1. 后雷达开机整数秒纪元估计；
2. 同步修正点云头、每点 `float64 timestamp` 和后雷达 IMU；
3. 点云范围裁剪和 3D 体素降采样；
4. 点云、IMU、压缩相机频率限制；
5. 通过 `/remote/*` 发布优化流，不改变导航使用的厂商原始话题。

后雷达在 PPS 锁定、GPRMC 缺失时仍保持正确的秒边界。估计器在 NX 时钟
同步后采集 20 帧，选择稳定的整数 Unix 纪元偏移。雷达重启导致时间回跳时，
输出会暂停并重新锁定，避免错误时间进入本机或后续融合。

## 构建

```bash
source /opt/ros/humble/setup.bash
cd /home/aleafofwutong/nav/ATEC-mapping_navigation
colcon build --symlink-install --packages-select \
  fastlio_terrain_navigation fastlio_terrain_navigation_cpp \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## 回退边界

C++ 网关只发布新话题，不发布速度，不修改 `/front_lidar`、`/rear_lidar` 或
相机原始话题。停止 `m1-sensor-gateway.service` 即可完全回退；Python 导航包
和厂商传感器进程不受影响。
