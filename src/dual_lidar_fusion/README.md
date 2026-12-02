# 双雷达 Pre-LIO 融合

本包是哨兵导航工作区的 ROS 2 Humble 感知组件。普通 MID360 和 MID360 Agras 分别发布官方 Livox `CustomMsg`。融合节点统一两路点的时间窗和坐标系，生成保留逐点采样时间的点云，供 Point-LIO 做状态估计和建图。普通 MID360 是默认主雷达，Point-LIO 使用它的 IMU。Agras 驱动源码已纳入本仓库，来源见 [Agras 驱动版本说明](../mid360-agras-ros/UPSTREAM.md)。

## 系统接口

以下话题为相对名称，由各节点的 ROS 命名空间解析。两个输入 Frame 应与 `robot_description` 发布的 TF 一致。

| 默认话题 | 类型 | Frame | 发布方与用途 |
| --- | --- | --- | --- |
| `livox/lidar` | `livox_ros_driver2/msg/CustomMsg` | `front_mid360` | 普通 MID360 驱动发布。三个模式都使用的数据源。 |
| `agras/livox/lidar` | `livox_ros_driver2/msg/CustomMsg` | `agras_mid360` | Agras 兼容驱动发布，供 `auto` 和 `dual` 使用。 |
| `livox/lidar_fused` | `livox_ros_driver2/msg/CustomMsg` | `front_mid360` | 融合节点的正式输出。实验 Launch 中的 Point-LIO 在三种模式下均订阅此话题。 |
| `livox/lidar_fused/pointcloud` | `sensor_msgs/msg/PointCloud2` | `front_mid360` | 融合节点可选发布，供 RViz 检查正式输出的内容和坐标系。 |
| `livox/lidar_fused_preview` | `sensor_msgs/msg/PointCloud2` | `front_mid360` | 融合节点发布的双路空间预览。两个窗口匹配即可预览，预览出现时应通过诊断确认时钟状态。 |
| `lidar_fusion/sync_verified` | `std_msgs/msg/Bool` | — | PTP 监测发布器提供公共时钟有效状态，融合节点据此决定是否允许正式双路输出。 |
| `lidar_fusion/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | — | 融合节点定期发布运行状态、点数、丢弃和延迟信息。 |
| `livox/imu` | `sensor_msgs/msg/Imu` | 由驱动发布 | 普通 MID360 驱动直接提供给实验 Launch 中的 Point-LIO。融合节点只处理点云。 |

工作区普通 MID360 驱动的 `livox/lidar/pointcloud` 显示该设备的原始点云。`livox/lidar_fused/pointcloud` 对应融合节点实际输出的同一帧。`auto` 回退时显示主雷达，`dual` 等待有效时钟和匹配数据时暂停发布。两个 PointCloud2 输出使用 Best Effort、Volatile、深度 5，正式 CustomMsg 输出使用 Reliable、Volatile、深度 16。

节点从 TF 读取 `front_mid360 ← agras_mid360`，将副雷达点转换到主雷达坐标系。每点以整数纳秒恢复绝对时间 `timebase + offset_time`，按公共半开时间窗归集。输出按时间排序，以首点重建 `header.stamp`、`timebase` 和 `offset_time`，保留反射率、Tag 和线号。两路 PointCloud2 具有相同字段布局，坐标单位为米，`intensity` 来自反射率，`timestamp` 存储 FLOAT64 绝对纳秒。需要精确到整数纳秒的逐点时间时使用 CustomMsg。

| 模式 | 输出规则 |
| --- | --- |
| `auto`（默认） | 时间验证有效且双路覆盖当前窗口时输出融合点云。副雷达超时、窗口无匹配或验证失效时输出主雷达点云，恢复后从新窗口开始融合。 |
| `single` | 输出主雷达点云，适用于单雷达基线和对照。 |
| `dual` | 双路数据与时间验证均有效时发布融合 CustomMsg。启用预览时，未验证的双路数据可单独用于 RViz 检查。 |

## 构建与部署

北极熊实车导航的普通入口和静态地图入口都支持 `lidar_mode`。默认 `single` 只启动普通 MID360 驱动。`dual` 和 `auto` 自动启动 Agras，继续使用普通 MID360 的 IMU。实车入口可用 `agras_config` 指定 Agras 设备 YAML。启动前按实际主机 IP 和设备目的地址核对两份驱动配置，ROS 相关终端使用同一域，例如 `ROS_DOMAIN_ID=6`。以下章节给出单独运行融合和 Point-LIO 实验的步骤。

在 Ubuntu 22.04、ROS 2 Humble 环境中，按哨兵工作区的依赖说明准备 Livox SDK2、Point-LIO 和常规 ROS 依赖。普通 Git 克隆已包含本项目的两个驱动和融合源码。工控机容器使用 host 网络。在导航仓库根目录执行：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to mid360_agras_driver dual_lidar_fusion point_lio pb2025_nav_bringup
source install/setup.bash
```

实车默认地址为工控机雷达网口 `192.168.1.20/24`、普通 MID360 `192.168.1.107`、Agras `192.168.1.10`。两台雷达发往同一主机，点云和 IMU 的目标 UDP 端口分别为普通 MID360 的 56301/56401、Agras 的 60001/60003。

### 1. 配置工控机公共时钟（一次性）

在工控机宿主机上把雷达专用网口设为静态 `192.168.1.20/24`。用 `ip -br -4 addr` 确认承载该地址的接口名。以下命令从导航仓库根目录执行，示例中的 `enp1s0` 要换成实际接口。该雷达网络应只有一个 PTP 主时钟，先结束之前手动运行的雷达 `ptp4l` 和抓包监测进程。

```bash
sudo apt-get install linuxptp
pkg=src/dual_lidar_fusion
sudo install -D -m 0644 "$pkg/config/ptpv2_bench.cfg" /etc/lidar-ptp/ptpv2_bench.cfg
sudo install -D -m 0644 "$pkg/tools/mid360_ptp_guard.py" /usr/local/lib/lidar-ptp/mid360_ptp_guard.py
sudo install -m 0644 "$pkg"/systemd/*.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now lidar-ptp-guard@enp1s0.service
systemctl status lidar-ptp@enp1s0.service lidar-ptp-guard@enp1s0.service
```

监测服务会启动同一网口的 PTPv2 UDP/IPv4 主时钟。它用 `pmc` 检查主时钟，并检查两台雷达的四路 UDP 数据，向 `/run/lidar-ptp/state.json` 写入验证状态。对时服务成功启动和雷达已经锁定是两个独立状态。

创建工控机 ROS 容器时添加以下目录挂载。挂载整个目录可使容器看到监测进程原子替换后的状态文件。已有容器需要在创建配置中添加挂载并重新创建。

```bash
-v /run/lidar-ptp:/run/lidar-ptp:ro
```

实车 Launch 在 `dual`、`auto` 模式下自动发布当前命名空间的 `lidar_fusion/sync_verified`，继承 `ROS_DOMAIN_ID`（本车使用 6）。状态文件缺失、过期或有数据流失锁时，验证为假。`auto` 使用主雷达，`dual` 等待有效双路数据。`single` 无需配置 PTP。

下面的独立实验入口只启动融合或建图。使用该入口时，另开一个已加载工作区的 ROS 终端发布验证状态，话题前缀与实验命名空间一致。

```bash
export ROS_DOMAIN_ID=6
ros2 run dual_lidar_fusion mid360_ptp_guard publish --state /run/lidar-ptp/state.json --topic /fusion_lio_test/lidar_fusion/sync_verified
```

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

[双雷达点云预设](rviz/fusion_preview.rviz) 默认启用 `Dual LiDAR Preview`。检查正式输出时，启动时加 `publish_pointcloud2:=true`，在 RViz 启用 `Point-LIO Input Cloud`，并取消勾选 `Dual LiDAR Preview` 以免叠加显示。预设使用 `/fusion_test`，若按上述示例运行，需将所选显示项的 Topic 前缀改成 `/fusion_lio_test`。

```bash
ros2 launch dual_lidar_fusion fusion.launch.py \
  namespace:=fusion_test mode:=auto publish_pointcloud2:=true
rviz2 -d src/dual_lidar_fusion/rviz/fusion_preview.rviz
```

无公共时钟时，可用 `mode:=dual` 进行独立预览。预览仍要求两路数据落入同一时间窗并满足重叠条件。

## 运行参数

### 融合节点

默认参数见 [fusion.yaml](config/fusion.yaml)。这些参数在节点启动时读取，修改后重启节点。相对话题随启动命名空间解析，例如 `namespace:=fusion_test` 将 `livox/lidar` 解析为 `/fusion_test/livox/lidar`。设备已在不同命名空间运行时，可在 YAML 中用绝对话题指向各自的数据源。各点云输入及启用的输出应使用独立话题。

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `mode` | `auto` | 双路经验证且时间窗匹配时使用双雷达，其他情况用主雷达。可设为 `single` 固定使用主雷达，或 `dual` 仅发布通过验证的双雷达帧。 |
| `primary_topic` | `livox/lidar` | 普通 MID360 的 CustomMsg 输入。它提供单雷达输出及双雷达输出的主路数据。 |
| `secondary_topic` | `agras/livox/lidar` | Agras 的 CustomMsg 输入。`single` 模式下不订阅。 |
| `output_topic` | `livox/lidar_fused` | 三种模式共用的正式 CustomMsg 输出，供 Point-LIO 使用。 |
| `pointcloud2_topic` | `livox/lidar_fused/pointcloud` | 正式输出的 PointCloud2 镜像话题。改名时同步设置 RViz 的 Topic。 |
| `preview_topic` | `livox/lidar_fused_preview` | 独立双路预览话题，用于检查共视区域和 TF 对齐。 |
| `sync_status_topic` | `lidar_fusion/sync_verified` | 接收时钟验证布尔状态。收到 `false` 或验证超时时，后续窗口暂停正式双路输出。 |
| `primary_frame` | `front_mid360` | 主路消息必须具有此 Frame。输出和 RViz Fixed Frame 使用同一坐标系。 |
| `secondary_frame` | `agras_mid360` | 副路消息必须具有此 Frame。通过 TF 将副路点转换到 `primary_frame`，两者应与机器人描述一致。 |
| `publish_preview` | `true` | 在 `auto` 和 `dual` 发布匹配的双路预览。`single` 模式下不创建预览发布端。 |
| `publish_pointcloud2` | `false` | 开启正式输出镜像。发布帧与正式 CustomMsg 一一对应，关闭时节省带宽。 |
| `window_ms` | `50` | 按绝对采样时间划分窗口，范围 1–1000 ms。有连续数据时，50 ms 对应每秒最多约 20 个正常窗口。 |
| `max_wait_ms` | `120` | 从收到窗口中首个主路点起最多等待的时间，范围 1–2000 ms。到期按当前模式输出主路或丢弃未匹配的窗口。 |
| `min_window_overlap_ms` | `0` | 同一窗口内两路采样时间覆盖区间至少需要重叠的毫秒数。`0` 允许端点刚好相接，仍要求两路覆盖区间相交。 |
| `max_input_span_ms` | `150` | 每条输入里允许的最大 `offset_time`，范围 1–1000 ms。超过上限会拒收整帧。 |
| `max_clock_step_ms` | `1000` | 使用实时时钟时，比较相邻帧的采样时间增量和接收间隔。前者超出后者的差大于该阈值时，拒收该帧并撤销当前时钟验证。范围 1–10000 ms。 |
| `secondary_time_offset_ns` | `0` | 经标定的副路时间修正，单位纳秒。正值把副路时间向后移，绝对值须小于 1000000000。 |
| `max_buffered_windows` | `8` | 每路最多保留的待处理窗口，范围 2–64。超限时淘汰最早的窗口。 |
| `max_points_per_window` | `100000` | 单路每个窗口的最大点数，也是单条输入的点数上限，范围 1–1000000。溢出窗口不用于正式点云。 |
| `sync_timeout_ms` | `1000` | 自最后一次收到 `true` 起，时钟验证仍有效的最长时间，范围 1–10000 ms。 |
| `fused_lidar_id` | `0` | 写入正式输出 CustomMsg 的 `lidar_id`，范围 0–255。单路和双路使用相同 ID。 |

默认每秒发布一次诊断。用 `active_output` 区分 `single`、`dual` 和 `waiting`，用 `time_sync_verified` 确认时钟状态。用 `last_output_points` 和各类窗口计数核对点数及回退情况，用 `tf_failures` 排查外参 TF，用 `last_queue_wait_ms` 和 `last_build_ms` 查看等待和组帧时间。窗口内首点差 `last_window_start_delta_ms` 用于评估组帧，逐点采样对齐误差用共视运动目标测量。

### Launch 参数

[`fusion.launch.py`](launch/fusion.launch.py) 只启动融合节点，要求驱动、TF 和时钟验证由各自入口提供。

| 参数 | 默认值 | 作用 |
| --- | --- | --- |
| `params_file` | 安装目录中的 `config/fusion.yaml` | 指定融合节点 YAML。 |
| `namespace` | 空 | 设置节点及相对话题的命名空间。空值对应根命名空间。 |
| `mode`、`output_topic` | 空 | 传值时覆盖 YAML 的同名参数。 |
| `publish_pointcloud2`、`pointcloud2_topic` | 空 | 传值时覆盖 YAML 的同名参数。开关接受 `true` 或 `false`。 |

[`point_lio_experiment.launch.py`](launch/point_lio_experiment.launch.py) 同时启动融合节点和 Point-LIO，供独立建图及与单雷达对照。

| 参数 | 默认值 | 作用 |
| --- | --- | --- |
| `namespace` | 空 | 两个节点共用的命名空间。 |
| `mode` | `auto` | 覆盖融合模式。`single` 同样通过融合节点送点云给 Point-LIO。 |
| `fusion_params_file` | 空 | 指定融合节点 YAML。留空使用 `config/fusion.yaml`。 |
| `fused_topic` | `livox/lidar_fused` | 同时设置融合节点的 CustomMsg 输出和 Point-LIO 的点云输入。镜像话题通过 `pointcloud2_topic` 单独设置。 |
| `publish_pointcloud2`、`pointcloud2_topic` | 空 | 传给融合节点，覆盖镜像的发布开关和话题。 |
| `imu_topic` | `livox/imu` | 供 Point-LIO 使用的 IMU，默认来自普通 MID360。改用其他 IMU 时应给出适用的 `point_lio_params_file`。 |
| `point_lio_params_file` | 空 | Point-LIO 基础配置。留空读取导航的 `config/reality/nav2_params.yaml`。 |
| `point_lio_gravity_params_file` | 空 | 指定重力覆盖文件。使用默认基础配置时，自动加载 `config/point_lio_mid360_gravity.yaml`。提供自定义基础配置时，可按需显式提供覆盖文件。 |

[重力覆盖文件](config/point_lio_mid360_gravity.yaml) 记录试验安装姿态的设置。`mapping.acc_norm` 为静止 IMU 加速度范数标定值（`0.996580 g`）。`mapping.gravity` 与 `mapping.gravity_init` 默认均为 `[-0.138121, 0.003391, -9.809027] m/s²`，分别用于重力估计参数和初始化。`mapping.lidar_time_inte` 默认 `0.05 s`，对应当前 50 ms 融合窗口。更换窗口长度时应同时核对该 LiDAR 时间参数与实际输出间隔。

### 公共时钟监测

| 命令 | 参数 | 默认值 | 作用 |
| --- | --- | --- | --- |
| `capture` | `--interface` | 必填 | 只读监听雷达网络的网口。 |
| `capture` | `--master-socket` | 必填 | `ptp4l` 的本地管理 socket，用于查询主时钟状态。 |
| `capture` / `publish` | `--state` | 必填 | 状态 JSON 的路径。`capture` 写入，`publish` 从同一工控机读取。 |
| `capture` | `--stream IP:PORT` | 普通 MID360 `192.168.1.107:56301`、`:56401`，Agras `192.168.1.10:60001`、`:60003` | 按源 IP 和目标 UDP 端口筛选报文。自定义时重复四次，分别覆盖两台雷达的点云和 IMU。 |
| `capture` | `--pmc` | `pmc` | LinuxPTP 管理程序的命令名或路径。 |
| `capture` | `--max-skew-ms` | `20` | 设备时间与内核收包时间之差的绝对值上限，单位 ms，包含网络和处理延迟。 |
| `publish` | `--topic` | `/lidar_fusion/sync_verified` | 发布时钟验证心跳。使用命名空间时，显式指定与融合节点 `sync_status_topic` 解析结果一致的绝对话题。 |

[PTP 配置](config/ptpv2_bench.cfg) 中，`network_transport=UDPv4` 使用 IPv4，`delay_mechanism=E2E` 选择端到端延迟机制，`time_stamping=software` 使用软件时间戳，`masterOnly=1` 将端口用于主时钟。`priority1` 和 `priority2` 均为 `16`，用于主时钟选择。

### 普通 MID360 驱动配置

| 参数 | 工控机配置值 | 作用 |
| --- | --- | --- |
| `user_config_path` | `config/mid360_ipc.json` | 启动命令传入的驱动设备配置。 |
| `frame_id` | `front_mid360` | 驱动点云的 Frame，应与 `primary_frame` 一致。 |
| `xfer_format` | `1` | 使用 CustomMsg 发布到 `livox/lidar`，供融合节点订阅。 |
| `publish_freq` | `20.0` Hz | 驱动聚合并发布点云的目标频率。融合节点另按 `window_ms` 分窗。 |
| `lidar_summary_info.lidar_type` | `8` | 设备型号标识为 MID360。 |
| `MID360.lidar_net_info` | 控制 `56100`、状态 `56200`、点云 `56300`、IMU `56400`、日志 `56500` | 雷达侧端口。 |
| `MID360.host_net_info` | 主机 `192.168.1.20`，对应端口为 `56101` 至 `56501`，日志 IP 留空 | 主机侧绑定和接收设置。修改点云或 IMU 接收端口时，同步更新时钟监测的 `--stream`。 |
| `lidar_configs[].ip` | `192.168.1.107` | 普通 MID360 的设备 IP。 |
| `lidar_configs[].pcl_data_type` / `pattern_mode` | `1` / `0` | 设备点云数据类型和扫描模式。 |
| `lidar_configs[].extrinsic_parameter` | 六项均为 `0` | 默认不在驱动内加变换。双雷达外参由机器人描述提供给融合节点。 |

Agras 启动示例使用 `namespace:=/fusion_lio_test/agras`，其 `livox/lidar` 解析到融合节点默认的副路输入。`frame_id:=agras_mid360` 对应 `secondary_frame`，`timestamp_source:=device` 选用设备时间，`passive:=true` 接收已配置的 UDP 流。

## 验收记录

| 项目 | 结果 |
| --- | --- |
| Humble 软件测试 | 三种模式、时间重建、跨窗、旋转平移、无效输入、掉线恢复及验证过期通过。已逐点比对正式输出与镜像，验证镜像默认关闭、`auto` 回退和 `dual` 等待时的镜像行为。 |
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
