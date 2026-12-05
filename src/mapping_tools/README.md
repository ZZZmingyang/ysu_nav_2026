# ROS2-Mapping-Toolkit

用于 ROS 2 建图数据的离线处理工具，串联 rosbag 录制、逐帧 PCD 导出、动态点云清理和二维栅格地图生成。

本工具位于 `ysu_nav_2026/src/mapping_tools/`，随导航仓库统一管理；`cleanup`、`pcd2pgm` 保留各自的源码、配置和许可证，通过外层脚本组织使用。

```text
已配准点云 + 里程计 + 静态 TF
              ↓ 录制
           ROS 2 bag
              ↓ bag_to_pcd
     逐帧 PCD + 传感器位姿
              ↓ cleanup
          清理后的 map.pcd
              ↓ pcd2pgm
        /map 占据栅格地图
              ↓ map_saver_cli
          map.pgm + map.yaml
```

[工具组成](#工具组成) · [环境与编译](#环境与编译) · [输入数据要求](#输入数据要求) · [使用流程](#使用流程) · [脚本与参数](#脚本与参数) · [输出文件](#输出文件) · [常见问题](#常见问题)

## 工具组成

| 工具 | 作用 | 输入 → 输出 |
| --- | --- | --- |
| [record_bag.launch.py](launch/record_bag.launch.py) | 录制地图导出所需的话题 | 已有 ROS 话题 → SQLite3 rosbag |
| [bag_to_pcd](tools/bag_to_pcd) | 按时间戳匹配配准扫描与位姿，并保存传感器 VIEWPOINT | rosbag → 逐帧 PCD、原始融合点云和轨迹 |
| [cleanup](src/cleanup/README.md) | 利用多帧自由空间与可见性证据清除动态物体残影 | 带位姿的逐帧点云 → 清理后的地图包和 map.pcd |
| [pcd2pgm](src/pcd2pgm/README.md) | 对 PCD 做高度与邻域滤波，生成占据栅格供预览和保存 | PCD → PointCloud2 和 OccupancyGrid |

```text
mapping_tools/
├── config/record_bag_qos.yaml   # 录制 /tf_static 的 QoS
├── launch/record_bag.launch.py  # 录包入口
├── scripts/                    # 编译、录制、转换、清理、预览及保存脚本
├── src/
│   ├── cleanup/                # 独立点云清理包
│   └── pcd2pgm/                # PCD 转占据栅格包
├── tools/bag_to_pcd            # rosbag 导出工具
├── data/                       # 运行时生成，已被 Git 忽略
└── README.md
```

## 环境与编译

运行环境为 **Ubuntu 22.04 / ROS 2 Humble / Bash**。`cleanup` 依赖 Eigen3、PCL 和 TBB；PCD 导出依赖 Python 的 `numpy`、`scipy`、`rosbags`；预览和保存分别使用 `rviz2` 与 `nav2_map_server`。

在已安装 ROS 2 Humble、初始化 rosdep 的机器上，从导航工作区安装依赖：

```bash
cd ~/ysu_nav_2026
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/mapping_tools/src --ignore-src --rosdistro humble -y
sudo apt install -y python3-numpy python3-scipy \
  ros-humble-rviz2 ros-humble-nav2-map-server
python3 -m pip install --user rosbags
```

编译两个工具包：

```bash
./src/mapping_tools/scripts/build.sh
```

构建使用 `Release`、`--symlink-install`，默认关闭测试。编译产物统一位于导航工作区根目录的 `build/`、`install/`、`log/`。已经完成整个导航工作区编译时，无需重复编译这两个包。

后续示例在工具目录执行：

```bash
cd ~/ysu_nav_2026/src/mapping_tools
```

脚本根据自身位置定位配置与工作区，运行 ROS 节点时自动加载导航工作区的 `install/setup.bash`。也可以从其他目录使用脚本的完整路径调用。

## 输入数据要求

录制前需要先运行雷达和产生配准点云、里程计的导航/建图程序。当前导出器使用下面的固定接口：

| 数据 | 话题与要求 |
| --- | --- |
| 配准点云 | `/registered_scan`，类型 `sensor_msgs/msg/PointCloud2`，`header.frame_id` 为 `odom` |
| 里程计 | `/odometry`，类型 `nav_msgs/msg/Odometry`，父坐标系 `odom`，子坐标系 `gimbal_yaw` |
| 静态外参 | `/tf_static` 中直接包含 `gimbal_yaw → front_mid360` |
| 时间同步 | 同一帧点云与里程计的 `header.stamp` 必须完全一致 |

完整导航链路中的 `sensor_scan_generation` 按配准点云时间戳发布 `/odometry`，默认 `robot_base_frame` 为 `gimbal_yaw`。实际录制前仍需核对消息和机器人 TF；使用非空命名空间时，话题名称也需同步适配。

**单独启动雷达驱动只能提供原始数据，不能直接满足此导出流程。** 独立 Point-LIO、FAST-LIO 或其他机器人的话题和坐标系可能不同，需要适配转换代码；仅重命名话题无法修正位姿与点云之间的变换关系。

已有带真实 `VIEWPOINT` 的逐帧 PCD，可以直接进入清理步骤。只有一张融合后的 PCD 时，可直接生成栅格地图；动态清理需要多帧点云与对应传感器位姿。

## 使用流程

### 1. 录制 rosbag

先启动导航/建图程序，再另开终端进入工具目录录制：

```bash
cd ~/ysu_nav_2026/src/mapping_tools
./scripts/record_bag.sh data/bags/site_run
```

不传路径时，默认保存为 `data/bags/mapping_年月日_时分秒/`。输出 bag 目录必须尚不存在。按 **Ctrl+C** 停止后，等待录制进程完成写盘。

该入口仅录制 `/registered_scan`、`/odometry`、`/tf_static`，不启动驱动和建图节点。静态 TF 使用 transient-local QoS，可接收仍由发布者保留的历史变换。

录好后检查实际数据：

```bash
source /opt/ros/humble/setup.bash
ros2 bag info data/bags/site_run
```

此录包入口用于离线地图导出。若要保存原始雷达、IMU、动态 TF 和算法中间数据以重跑 LIO，可使用导航仓库的 [nav_bag_tools 录制入口](../nav_bag_tools/launch/record_slam.launch.py)，并按实际设备、命名空间补齐其 [话题清单](../nav_bag_tools/config/slam_topics.yaml)。

### 2. 导出逐帧 PCD

```bash
./scripts/bag_to_pcd.sh data/bags/site_run
```

默认输出到 `data/new_run/`。点云保留在 `odom` 坐标系，PCD 的 `VIEWPOINT` 保存传感器到该坐标系的位姿；同时保存原始融合地图、轨迹和转换统计。导出时会剔除无效 XYZ，并按传感器原点保留距离大于 `0.2 m`、小于 `50 m` 的点。

脚本直接接收输入、输出路径，无需修改原 Python 工具中的 `BAG_PATH`。导出目录必须尚不存在。

### 3. 清理动态点云

```bash
./scripts/cleanup.sh
```

默认读取 `data/new_run/`，写入 `data/new_run_clean/`。脚本使用 `--pcd-frame world`，根据每帧 `VIEWPOINT` 恢复传感器局部点云后处理，最终生成融合地图 `map.pcd`。

输出目录必须不存在或为空，且位于输入目录之外。算法根据多帧观测判断动态残影，保留证据不足的点。输入格式、算法参数和库接口见 [cleanup 说明](src/cleanup/README.md)。

### 4. 发布占据栅格

```bash
./scripts/pcd2pgm.sh
```

默认加载 `data/new_run_clean/map.pcd`，持续发布 `/map`。**保持这个终端运行**，供后续预览和保存。

已有其他 PCD 地图时，可直接指定文件：

```bash
./scripts/pcd2pgm.sh /absolute/path/map.pcd
```

### 5. 预览与保存

在另一个终端进入工具目录，打开 RViz：

```bash
cd ~/ysu_nav_2026/src/mapping_tools
./scripts/rviz.sh
```

再另开终端保存地图：

```bash
cd ~/ysu_nav_2026/src/mapping_tools
./scripts/save_map.sh
```

默认生成 `data/maps/map.pgm` 和 `data/maps/map.yaml`。保存脚本读取 `/map`，拒绝覆盖同名 PGM 或 YAML；已有输出时，应指定新的保存前缀。

## 脚本与参数

### 命令速查

下表路径均以工具目录为例。所有面向用户的脚本支持 `--help`。

| 脚本 | 用法 | 默认行为 |
| --- | --- | --- |
| `build.sh` | `./scripts/build.sh [额外 CMake 参数]` | 在导航工作区编译 cleanup、pcd2pgm |
| `record_bag.sh` | `./scripts/record_bag.sh [bag 目录]` | 在 data/bags/ 下按时间命名 |
| `bag_to_pcd.sh` | `./scripts/bag_to_pcd.sh <bag 目录> [输出目录]` | 导出到 data/new_run/ |
| `cleanup.sh` | `./scripts/cleanup.sh [输入目录] [输出目录] [清理参数]` | 输入 data/new_run/，输出为输入目录名加 _clean |
| `pcd2pgm.sh` | `./scripts/pcd2pgm.sh [PCD 文件] [额外 ROS 参数]` | 加载 data/new_run_clean/map.pcd |
| `rviz.sh` | `./scripts/rviz.sh [RViz 参数]` | 使用包内 RViz 配置 |
| `save_map.sh` | `./scripts/save_map.sh [地图前缀] [map_saver 参数]` | 保存到 data/maps/map |

指定一组独立的输入、输出路径，路径含空格时加引号：

```bash
./scripts/bag_to_pcd.sh /absolute/path/bag data/run_01
./scripts/cleanup.sh data/run_01 data/run_01_clean --threads 8
./scripts/pcd2pgm.sh data/run_01_clean/map.pcd
```

保持栅格发布进程运行，在另一个终端保存：

```bash
cd ~/ysu_nav_2026/src/mapping_tools
./scripts/save_map.sh data/maps/site_01
```

### 地图处理参数

| 参数 | 当前默认值 | 说明 |
| --- | --- | --- |
| cleanup `--map-voxel` | `0.15 m` | 最终融合地图的降采样间距，`0` 保留全部点 |
| cleanup `--voxel-resolution` | `0.2 m` | 自由空间证据体素的边长 |
| cleanup `--free-observations` | `3` | 自由空间确认帧数 |
| cleanup `--threads` | `4` | 清理线程数 |
| pcd2pgm `map_resolution` | `0.05 m` | 栅格分辨率 |
| pcd2pgm `thre_z_min` / `thre_z_max` | `0.1 / 2.0 m` | 高度滤波范围 |
| pcd2pgm `thre_radius` | 脚本覆盖为 `0.5 m` | 邻域滤波半径，适配默认地图降采样间距 |
| pcd2pgm `thres_point_count` | `10` | 邻域滤波的最少邻点数 |

pcd2pgm 的其他参数沿用 [pcd2pgm.yaml](src/pcd2pgm/config/pcd2pgm.yaml)。原 YAML 中的 PCD 文件路径由脚本传入的路径覆盖，`thre_radius` 也由脚本覆盖；可通过追加 ROS 参数调整：

```bash
./scripts/cleanup.sh data/run_01 data/run_02_clean --threads 8 --map-voxel 0.1
./scripts/pcd2pgm.sh data/run_02_clean/map.pcd \
  -p map_resolution:=0.1 -p thre_radius:=0.4 \
  -p thre_z_min:=0.15 -p thre_z_max:=1.8
```

高度范围和坐标变换应根据地图坐标系及雷达安装方式设置。地图过稀时，需要同时核对降采样间距、邻域半径与最少邻点数。

## 输出文件

下面展示默认流程的主要产物；`data/` 在运行时生成，不纳入 Git 跟踪：

```text
data/
├── bags/site_run/             # metadata.yaml 与 SQLite3 数据库
├── new_run/
│   ├── pcd/000000.pcd         # 带 VIEWPOINT 的逐帧世界点云
│   ├── input_map.pcd          # 清理前的融合地图
│   ├── input_points.npy       # 导出的点坐标
│   ├── trajectory.npy         # 传感器轨迹
│   └── conversion.json        # 帧匹配、点数与输入信息
├── new_run_clean/
│   ├── clouds/               # 清理后的局部点云
│   ├── keyframes.txt         # 对应位姿与时间戳
│   ├── map.pcd               # 清理后的融合地图
│   └── cleanup.txt           # 参数、耗时与点数统计
└── maps/
    ├── map.pgm               # 占据栅格图像
    └── map.yaml              # 图像路径、分辨率、原点等元数据
```

PGM/YAML 用于二维栅格导航，PCD 用于点云预览或后续定位。将地图接入导航时，还需确认地图原点、坐标变换和对应的导航配置。

## 常见问题

| 现象 | 检查方法 |
| --- | --- |
| 提示先编译或找不到 cleanup / pcd2pgm | 运行 build.sh，确认导航根目录生成 install/setup.bash |
| 录包中缺少点云或里程计 | 检查完整导航链路是否运行，核对实际话题名称和命名空间 |
| 导出提示里程计坐标系错误或缺少静态 TF | 按输入要求检查父子坐标系；导出器读取指定的直接静态变换 |
| 导出没有匹配帧 | 检查点云与里程计 header.stamp 是否完全一致 |
| 输入只有一张融合 PCD | 直接进行栅格转换；动态清理需要逐帧点云与传感器位姿 |
| 栅格为空或点太少 | 检查高度范围、坐标变换、降采样间距和邻域滤波参数 |
| 保存地图超时 | 保持 pcd2pgm.sh 运行，确认 /map 持续发布且 ROS 域一致 |
| 输出目录已存在 | 导出换用新目录；清理使用新目录或空目录；保存地图使用新前缀 |

## 来源与许可

`cleanup` 从 `z-localization` 提取，保留 GPL-2.0-only 许可和原有来源声明，详见 [LICENSE](src/cleanup/LICENSE) 与 [NOTICE](src/cleanup/NOTICE)。`pcd2pgm` 沿用上游 Apache-2.0 许可，详见 [LICENSE](src/pcd2pgm/LICENSE)。工具包根目录另保留 [LICENSE](LICENSE)，各模块按自身许可证与来源声明管理。
