# 双雷达 Pre-LIO 融合

本包是哨兵导航工作区的 ROS 2 Humble 感知组件。普通 MID360 和 MID360 Agras 分别发布官方 Livox `CustomMsg`。融合节点统一两路点的时间窗和坐标系，生成保留逐点采样时间的点云，供 Point-LIO 做状态估计和建图。普通 MID360 是默认主雷达，Point-LIO 使用它的 IMU。Agras 驱动源码已纳入本仓库，来源见 [Agras 驱动版本说明](../mid360-agras-ros/UPSTREAM.md)。

## 系统接口

以下话题为相对名称，由各节点的 ROS 命名空间解析。两个输入 Frame 应与 `robot_description` 发布的 TF 一致。

| 接口 | 默认话题 | 类型 | Frame |
| --- | --- | --- | --- |
| 主雷达点云 | `livox/lidar` | `livox_ros_driver2/msg/CustomMsg` | `front_mid360` |
| 副雷达点云 | `agras/livox/lidar` | `livox_ros_driver2/msg/CustomMsg` | `agras_mid360` |
| 点云输出 | `livox/lidar_fused` | `livox_ros_driver2/msg/CustomMsg` | `front_mid360` |
| 双路预览 | `livox/lidar_fused_preview` | `sensor_msgs/msg/PointCloud2` | `front_mid360` |
| 时间验证 | `lidar_fusion/sync_verified` | `std_msgs/msg/Bool` | — |
| 融合诊断 | `lidar_fusion/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | — |
| 主 IMU | `livox/imu` | `sensor_msgs/msg/Imu` | 由驱动发布 |

节点从 TF 读取 `front_mid360 ← agras_mid360`，将副雷达点转换到主雷达坐标系。每点以整数纳秒恢复绝对时间 `timebase + offset_time`，按公共半开时间窗归集。输出按时间排序，以首点重建 `header.stamp`、`timebase` 和 `offset_time`，保留反射率、Tag 和线号。预览沿用 Livox PointCloud2 的绝对纳秒字段。

| 模式 | 输出规则 |
| --- | --- |
| `auto`（默认） | 时间验证有效且双路覆盖当前窗口时输出融合点云。副雷达超时、窗口无匹配或验证失效时输出主雷达点云，恢复后从新窗口开始融合。 |
| `single` | 输出主雷达点云，适用于单雷达基线和对照。 |
| `dual` | 双路数据与时间验证均有效时发布融合 CustomMsg。启用预览时，未验证的双路数据可单独用于 RViz 检查。 |

## 构建与部署

在 Ubuntu 22.04、ROS 2 Humble 环境中，按哨兵工作区的依赖说明准备 Livox SDK2、Point-LIO 和常规 ROS 依赖。普通 Git 克隆已包含本项目的两个驱动和融合源码。工控机容器使用 host 网络。在导航仓库根目录执行：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to mid360_agras_driver dual_lidar_fusion point_lio pb2025_nav_bringup
source install/setup.bash
```

工控机实测地址为主机 `192.168.1.20`、普通 MID360 `192.168.1.107`、Agras `192.168.1.10`。普通 MID360 使用 [工控机配置](config/mid360_ipc.json)。该配置只用于本融合链路，原导航入口使用其自身设备配置。

### 1. 建立公共时钟

在工控机专用的雷达网络上只运行一个主时钟。本机试验使用 LinuxPTP 的 **PTPv2 UDP/IPv4、E2E、软件时间戳**配置。工程自带 [试验主时钟配置](config/ptpv2_bench.cfg)。以下命令在工控机宿主机上运行，示例的 `enp1s0` 应替换为实际雷达网口：

```bash
install -d -m 0700 /tmp/rm-sentry-ptp
sudo ptp4l -i enp1s0 -m -f src/dual_lidar_fusion/config/ptpv2_bench.cfg \
  --uds_address /tmp/rm-sentry-ptp/master.sock
```

另开终端，在同一宿主机运行只读监测。需要 LinuxPTP 的 `pmc` 和 Linux 原始套接字权限。

```bash
sudo python3 src/dual_lidar_fusion/tools/mid360_ptp_guard.py capture \
  --interface enp1s0 --master-socket /tmp/rm-sentry-ptp/master.sock \
  --state /tmp/rm-sentry-ptp/state.json
```

监测器通过 `pmc` 核对主时钟状态，同时检查两台雷达的四路 UDP 数据。四路持续使用同步时间且通过时间范围、连续性和新鲜度检查后，才生成有效状态。可重复传入 `--stream IP:PORT`，为两台雷达各指定点云与 IMU 的实际源 IP 和目标端口。默认 20 ms 只用于时钟状态检查。运动中逐点对齐误差应通过独立实测评估。

在 ROS 容器中将状态目录挂载为只读，再启动状态发布：

```bash
ros2 run dual_lidar_fusion mid360_ptp_guard publish \
  --state /tmp/rm-sentry-ptp/state.json \
  --topic /fusion_lio_test/lidar_fusion/sync_verified
```

状态文件、监测实例和 ROS 发布实例应位于同一台工控机。任一路失去同步、状态过期或检测到时间跳变时，融合节点会停止双路输出。使用 `auto` 时按表中的规则回退。

### 2. 启动两个驱动与 TF

下面各命令在已加载工作区的独立终端运行。工控机和本机 RViz 使用一致的 ROS 域。示例为域 `6`。

```bash
export ROS_DOMAIN_ID=6 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp

ros2 run livox_ros_driver2 livox_ros_driver2_node --ros-args \
  -r __ns:=/fusion_lio_test \
  -p user_config_path:="$PWD/src/dual_lidar_fusion/config/mid360_ipc.json" \
  -p frame_id:=front_mid360 -p xfer_format:=1 -p publish_freq:=20.0

ros2 launch mid360_agras_driver msg_MID360_launch.py \
  namespace:=/fusion_lio_test/agras frame_id:=agras_mid360 \
  timestamp_source:=device passive:=true
```

Agras 的被动模式接收当前已发送的数据。机械描述应发布两台雷达间的固定 TF。普通 MID360 的 IMU 通过 `/fusion_lio_test/livox/imu` 交给 Point-LIO。更换 IMU 时，同时配置 `imu_topic` 和对应的 `point_lio_params_file`，确保主雷达至所选 IMU 的外参有效。

### 3. 启动融合或建图

只运行融合节点时：

```bash
ros2 launch dual_lidar_fusion fusion.launch.py namespace:=fusion_lio_test mode:=dual
```

运行 Point-LIO 实验时，使用下面的入口代替单独的融合启动：

```bash
ros2 launch dual_lidar_fusion point_lio_experiment.launch.py \
  namespace:=fusion_lio_test mode:=auto imu_topic:=livox/imu
```

默认实机配置叠加 [实测重力参数](config/point_lio_mid360_gravity.yaml)。它对应当前测试安装姿态。更换安装姿态或 IMU 后，需要重新核对重力与外参。自定义基础配置使用 `point_lio_params_file`，可另用 `point_lio_gravity_params_file` 显式指定重力覆盖。原单雷达导航入口可作为对照。

本机 RViz2 从导航仓库根目录运行：

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=6 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
rviz2 -d src/dual_lidar_fusion/rviz/point_lio_mapping.rviz
```

[建图预设](rviz/point_lio_mapping.rviz) 在 `camera_init` 中显示 `cloud_registered` 和轨迹。建图配置启用 `publish.path_en` 与 `publish.scan_publish_en`。短程建图可启用 `pcd_save.pcd_save_en` 并将 `pcd_save.interval` 设为 `-1`，正常退出时 Point-LIO 在其编译时源码目录的 `PCD/` 下保存 `scans.pcd`。需要定期落盘时，将 `pcd_save.interval` 设为正的帧数，按段保存 `scans_*.pcd`。停止顺序为先退出 Point-LIO 并确认文件写完，再关闭驱动、状态发布、监测器与主时钟。

[双雷达点云预设](rviz/fusion_preview.rviz) 默认显示 `/fusion_test/livox/lidar_fused_preview`。在上面的命名空间运行时，将显示的话题切换到 `/fusion_lio_test/livox/lidar_fused_preview`。无公共时钟时，可让两路保留主机收包时间并以 `mode:=dual` 做预览验收。

## 运行参数

参数文件为 [fusion.yaml](config/fusion.yaml)。`params_file` 可以替换整份参数文件。独立启动入口支持用 `mode`、`output_topic` 覆盖对应参数。若两台驱动位于不同命名空间，可以改用绝对话题。

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `window_ms` | 50 | 公共窗口长度。 |
| `max_wait_ms` | 120 | 组帧等待上限。 |
| `min_window_overlap_ms` | 0 | 两路点时间覆盖区间的最小交集。 |
| `max_input_span_ms` | 150 | 单次输入允许的逐点偏移上限。 |
| `max_clock_step_ms` | 1000 | 实时时钟前跳检测阈值。 |
| `secondary_time_offset_ns` | 0 | 已标定的副雷达偏移。正值将点时间向后移。 |
| `max_buffered_windows` / `max_points_per_window` | 8 / 100000 | 单路缓存上限。 |
| `sync_timeout_ms` | 1000 | 时钟验证信号生存时间。 |

诊断提供输出模式、输入点数、过期数据、TF 失败、未匹配窗口及延迟。窗口内的首点差用于评估组帧。实际采样对齐误差用共视运动目标测量。

## 验收记录

| 项目 | 结果 |
| --- | --- |
| Humble 软件测试 | 三种模式、时间重建、跨窗、旋转平移、无效输入、掉线恢复及验证过期通过。 |
| 无同步实机测试 | 双雷达 RViz 预览可见。生产 CustomMsg 的 `auto` 按要求回退普通 MID360。 |
| PTPv2 实机静止测试 | 两台雷达的点云和 IMU 均锁到工控机主时钟。两轮约 29 秒的复测分别发出 578 和 576 个双雷达窗口，单雷达窗口均为 0，融合帧点数中位数约 1.66–1.71 万。Point-LIO 配准点云为 20 Hz，静止终点位移约 1.4–1.6 cm。 |
| 单雷达建图对照 | 工控机建图点云和轨迹可在本机 RViz2 查看，正常退出保存约 286 万点的 PCD。 |

软件测试可从已加载工作区的导航根目录运行：

```bash
python3 src/dual_lidar_fusion/test/ptp_guard_test.py
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=187 python3 src/dual_lidar_fusion/test/fusion_smoke.py
```

实机验收分为固定 TF、主时钟状态、双雷达数据流和运动建图。运动回放需要记录两路原始点云、主 IMU、TF、时间验证和融合诊断。首版已验证双雷达静止链路。双雷达运动闭环、外参实测精度和地图重影对照属于下一阶段。

融合分窗设计参考 [navi_minco_bit](https://github.com/Walker152/navi_minco_bit) 的排队、过期丢弃和逐点时间重算。
