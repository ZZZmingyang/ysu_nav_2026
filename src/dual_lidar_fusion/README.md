# 双雷达 Pre-LIO 融合

`dual_lidar_fusion` 是 ROS 2 Humble 功能包。它订阅两路官方 `livox_ros_driver2/msg/CustomMsg`，把副雷达点变换到主雷达坐标系，再将保留逐点时间的点云送给 Point-LIO。普通 MID360 和 Agras 各自使用原驱动。输出使用独立话题 `livox/lidar_fused`。

## 构建

在含有 Livox 消息包的导航工作区根目录执行：

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to dual_lidar_fusion
source install/setup.bash
```

单独运行融合只需要 ROS 2、Livox 消息包和两路点云源。Point-LIO 实验入口还需要工作区中的 `point_lio` 和 `pb2025_nav_bringup`。

## 雷达、模式与可视化

同一个 ROS 命名空间下，默认使用下面的话题。话题可在 [融合参数](config/fusion.yaml) 中重新指定，绝对话题适合连接位于不同命名空间的驱动。

| 数据 | 默认话题 | 消息和坐标系 |
| --- | --- | --- |
| 普通 MID360 | `livox/lidar` | `CustomMsg`，`front_mid360` |
| MID360 Agras | `agras/livox/lidar` | `CustomMsg`，`agras_mid360` |
| 供 Point-LIO 订阅 | `livox/lidar_fused` | `CustomMsg`，`front_mid360` |
| 双雷达预览 | `livox/lidar_fused_preview` | `PointCloud2`，`front_mid360` |
| 普通 MID360 的 IMU | `livox/imu` | Point-LIO 实验入口的默认 IMU |

运行现有 `robot_description` 启动入口以提供静态 TF。融合节点查找 `front_mid360 ← agras_mid360`，也就是把 Agras 坐标下的点变换到普通 MID360 坐标系。外参由机械描述统一维护。驱动的消息头需要使用与 TF 对应的坐标系名称。

| 模式 | 行为 |
| --- | --- |
| `auto`（默认） | 时间基准已验证且两路覆盖当前窗口时输出双雷达点云。副雷达掉线、超时、匹配失败或验证过期时输出主雷达点云。恢复后从新窗口开始合并。 |
| `single` | 按公共窗口输出主雷达点云，适合单雷达对照。 |
| `dual` | 双路有效且时间已验证才向 Point-LIO 话题发布。时间未验证时，可用独立的 PointCloud2 话题看双雷达预览。 |

专门看双雷达预览时，让普通 MID360 位于 `/fusion_test`，Agras 位于 `/fusion_test/agras`，并使用对应的 Frame。工控机启动融合节点：

```bash
export ROS_DOMAIN_ID=6 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 launch dual_lidar_fusion fusion.launch.py namespace:=fusion_test mode:=dual
```

本机 Humble Docker 从导航仓库根目录运行：

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=6 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
rviz2 -d src/dual_lidar_fusion/rviz/fusion_preview.rviz
```

[双雷达 RViz 预设](rviz/fusion_preview.rviz) 使用 `front_mid360`、Best Effort 和 0.3 秒累积。通过 `params_file` 可指定融合参数文件，通过 `mode` 和 `output_topic` 可临时覆盖对应参数。

## 时间处理与诊断

每路输入必须满足 `header.stamp == timebase`。节点用整数纳秒 `timebase + offset_time` 恢复逐点时间，把点放入公共的半开时间窗。两路数据覆盖窗口后，对点排序，以融合后首点为 `timebase` 重算 `offset_time`，保留反射率、`tag` 和 `line`。预览中的 `timestamp` 使用 Livox 的绝对纳秒格式。

| 参数 | 默认 | 用途 |
| --- | --- | --- |
| `window_ms` | 50 | 组帧长度。 |
| `max_wait_ms` | 120 | 关闭窗口前的等待上限。跨工控机测试可根据诊断调整。 |
| `min_window_overlap_ms` | 0 | 两路逐点时间覆盖区间最小交集。 |
| `max_input_span_ms` | 150 | 单条输入消息允许的最大逐点偏移。 |
| `max_clock_step_ms` | 1000 | 实时时间源前跳检测阈值。 |
| `secondary_time_offset_ns` | 0 | 已标定的副雷达固定偏移，正值将其点时间向后移。 |
| `max_buffered_windows` / `max_points_per_window` | 8 / 100000 | 单路缓存上限。 |
| `sync_status_topic` / `sync_timeout_ms` | `lidar_fusion/sync_verified` / 1000 | 外部时间验证信号及有效期。 |

`sync_status_topic` 接收独立验证器持续发布的 `std_msgs/msg/Bool`。本包首版没有内置 gPTP 验证器，默认无验证信号。验证器需要实测两路共用同一个可靠时钟，并持续监测锁定状态。false、超时或检测到明显的时钟跳变会撤销验证。当前两台实机均观测到过 `time_type=0`。同机收包时间可用于观察预览，运动目标测试才能量化采样对齐误差。

在 `lidar_fusion/diagnostics` 可查看实际输出模式、输入帧和点数、拒收和过期点数、TF 失败、未匹配窗口、最后一次窗口首点差及组帧等待时间。首点差用于观察聚合行为，不能单独用来判断同步精度。

## 接入 Point-LIO 与建图

```bash
ros2 launch dual_lidar_fusion point_lio_experiment.launch.py \
  namespace:=fusion_lio_test mode:=auto imu_topic:=livox/imu
```

实验入口同时启动融合和 Point-LIO。IMU 默认选普通 MID360，使用 `front_mid360` 及其到主 IMU 的标定外参。`fused_topic` 同时设置融合发布话题和 Point-LIO 订阅话题。驱动位于另外的命名空间时，给 `fusion_params_file` 指定绝对输入话题，并给 `imu_topic` 指定对应的主 IMU。

默认实机配置会叠加 [普通 MID360 的重力参数](config/point_lio_mid360_gravity.yaml)，它基于当前静止测试姿态。切换 IMU 时，提供匹配命名空间的 `point_lio_params_file`，其中包含对应的外参、单位和重力配置。可通过 `point_lio_gravity_params_file` 再显式覆盖重力参数。Point-LIO 负责按点时间进行运动处理和状态估计。融合节点默认关闭下采样。

建图实验打开 `publish.path_en` 和 `publish.scan_publish_en`，在本机同一个 ROS 域打开：

```bash
rviz2 -d src/dual_lidar_fusion/rviz/point_lio_mapping.rviz
```

[建图 RViz 预设](rviz/point_lio_mapping.rviz) 使用 `camera_init`，显示 `/fusion_lio_test/cloud_registered` 最近 60 秒的点云和 `/fusion_lio_test/path`。短程建图时打开 `pcd_save.pcd_save_en` 并设置 `pcd_save.interval: -1`。Point-LIO 正常退出时将累积点云写入其编译时源码路径下的 `PCD/scans.pcd`，该目录需要可写。

## 测试与已验证范围

加载构建产物后，从导航仓库根目录运行：

```bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=187 python3 src/dual_lidar_fusion/test/fusion_smoke.py
```

合成输入覆盖默认 `auto` 和另外两种模式、平移旋转、逐点时间重建、跨窗、时间偏移、无效帧、掉线恢复和验证过期。实机复现可录制两路原始点云、主 IMU、`/tf`、`/tf_static`、诊断以及存在时的时钟验证信号。先在静止墙面核对外参，再回放平移或转动的记录。时间基准尚未验证的录包使用 `dual` 预览。使用模拟时钟时，播放加 `--clock`，并在融合参数中设置 `use_sim_time: true`。

2026-11-30 的工控机测试：

- 两台实机在 `dual` 模式发出 196 帧预览，每帧中位数 18,119 点。时间未验证时，`auto` 实机按预期退回普通 MID360。
- 普通 MID360 经融合节点接入 Point-LIO，约 25.4 秒静止测试中配准点云为 20 Hz，终点偏移约 9.0 cm，最大姿态偏差约 3.0°。
- 本机 Docker 的 RViz2 收到并显示融合预览、配准点云与轨迹。建图测试正常退出，保存并校验了约 286 万点的 PCD。

待验证项包括两台同时锁定 gPTP、真实运动中的双雷达对齐误差，以及双雷达参与 Point-LIO 时的建图效果。

参考 [navi_minco_bit](https://github.com/Walker152/navi_minco_bit) 的双雷达排队、过期数据丢弃和逐点时间重算思路。
