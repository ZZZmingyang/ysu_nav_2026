# 双 MID360 独立底盘对照

在 ROS 2 Humble 和 Gazebo Fortress 中，半径 0.22 m 的圆形底盘从 (0, 0) 朝 +x 行驶，目标为 (3, 0) m。边长 0.50 m、高 0.25 m 的静态箱子位于 (1.50, 0) m。两台模拟雷达竖直安装，高度分别为 0.68 m 和 0.27 m，水平视场 360°，垂直视场 −7° 至 +52°。这里用 10 Hz 的规则 GPU 扫描近似 MID360 的视场。底盘位姿由 Gazebo 真值里程计提供。

两个模式均桥接和记录两路原始点云。适配器沿用参考改动中的字段与行步长检查，剔除无效坐标，并按 SDF 安装高度将扫描投到独立底盘坐标系。single 输出主雷达快照，dual 合并同一仿真时刻的两路快照。两轮使用相同的 Nav2 配置。局部和全局代价地图均从空白开始，障碍物层唯一的数据源是适配器输出。该实验覆盖从仿真点云到导航的链路，实车 Livox 逐点时序、Point-LIO 和其他底盘需要独立验证。

## 在 Humble 容器复现

在已安装项目依赖的 Humble 工作区中，从仓库根目录运行以下命令。选择两个空闲的相邻 ROS 域，脚本依次为每种模式启动新的 Gazebo 和 Nav2。每轮结束时关闭进程，输出目录包含运行日志及 JSON 记录。

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select ign_sim_pointcloud_tool rmu_gazebo_simulator pb2025_nav_bringup
source install/setup.bash
ROS_DOMAIN_ID=197 ros2 run pb2025_nav_bringup compare_mid360_cart.sh
```

单独启动其中一轮可用现有入口。将 `lidar_mode` 设为 `single` 即可运行基线。

```bash
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py world:=mid360_cart lidar_mode:=dual
```

## 2026-12-02 验收

| 相同场景 | single | dual |
| --- | ---: | ---: |
| 起点连续 10 帧，主 / 副雷达箱体回波数（每帧） | 0 / 88 | 0 / 88 |
| 导航输入中的箱体回波数（每帧） | 0 | 88 |
| 发目标前最后 5 张局部地图，箱体区域致命栅格数（每张） | 0 | 18 |
| Gazebo 底盘与箱子接触 | 首次接触后取消目标 | 0 次 |
| Nav2 结果 | CANCELED | SUCCEEDED |
| 终点位置误差 | 1.971 m | 0.096 m |

dual 的轨迹最大横向偏移为 1.045 m。按底盘圆形轮廓及箱体边界计算，里程计采样点的最小净距为 0.514 m。接触传感器全程收到 4291 条消息，最大采样间隔为 0.005 s。独立验收脚本同时检查导航动作状态、0.10 m 到达容差、轨迹净距和箱体接触。

![两轮底盘中心的实际轨迹，圆圈表示各自终点的底盘轮廓](results/paths.svg)

逐帧计数、局部栅格统计、接触记录和带时间戳的实际轨迹见 [single 原始记录](results/single.json.gz) 和 [dual 原始记录](results/dual.json.gz)。轨迹每行为仿真秒、x（m）、y（m）、偏航角（rad）。
