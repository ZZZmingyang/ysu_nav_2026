# ROS2-Mapping-Toolkit

ROS 2 建图相关离线工具。

本目录位于 `ysu_nav_2026/src/mapping_tools/`，随导航仓库统一管理。编译脚本在 `ysu_nav_2026` 根目录构建两个包，运行脚本加载导航工作区的 `install/setup.bash`。默认录包、PCD 和地图输出仍放在本目录的 `data/` 下，该目录已被 Git 忽略。

- [cleanup](src/cleanup/README.md)：独立动态点云清理包，支持原 `z-localization` 关键帧地图和带传感器 `VIEWPOINT` 的逐帧 PCD，可通过 colcon 或普通 CMake 构建。
- [pcd2pgm](src/pcd2pgm/README.md)：将 PCD 点云转换为 ROS 2 占据栅格地图，支持 RViz 预览和 PGM 地图保存。
- `tools/bag_to_pcd`：将已配准扫描及对应位姿导出为逐帧 PCD。
- [record_bag.launch.py](launch/record_bag.launch.py)：录制上述转换脚本需要的点云、里程计和静态 TF。

## 使用脚本

进入本工具目录后依次运行；脚本自动加载 ROS 和导航工作区环境，无需手动 source：

```bash
cd ~/ysu_nav_2026/src/mapping_tools
./scripts/build.sh                         # 编译两个包
./scripts/record_bag.sh                    # 录包，Ctrl+C 停止
./scripts/bag_to_pcd.sh data/bags/你的录包目录  # 导出到 data/new_run
./scripts/cleanup.sh                       # 清理后保存到 data/new_run_clean
./scripts/pcd2pgm.sh                       # 发布占据栅格，保持运行
```

在另一个终端预览或保存地图：

```bash
./scripts/rviz.sh                          # 可选：打开 RViz
./scripts/save_map.sh                      # 保存 data/maps/map.pgm 和 map.yaml
```

脚本也支持指定路径，路径含空格时加引号：

```bash
./scripts/record_bag.sh /path/to/bag
./scripts/bag_to_pcd.sh /path/to/bag /path/to/pcd_run
./scripts/cleanup.sh /path/to/pcd_run /path/to/clean_run --threads 8
./scripts/pcd2pgm.sh /path/to/clean_run/map.pcd
./scripts/save_map.sh /path/to/maps/my_map
```

录包和 PCD 导出的目标目录须不存在；清理目标目录可以为空，已有地图文件也不会被保存脚本覆盖。`bag_to_pcd.sh` 直接接收路径参数，无需修改原转换脚本。各脚本使用 `--help` 查看用法。默认脚本路径以项目目录为准，也可以从其他目录调用。

`pcd2pgm.sh` 默认将半径滤波半径设为 `0.5 m`，适配清理地图默认 `0.15 m` 的降采样间距；其他配置沿用原 YAML。可以追加 `-p thre_radius:=其他数值` 等 ROS 参数覆盖默认值。发布栅格后保持该脚本运行，在其他终端运行预览和保存脚本。

## 录制 rosbag

先启动机器人的雷达和建图程序，再在本工具目录运行（无需重新编译）：

```bash
source /opt/ros/humble/setup.bash
ros2 launch ./launch/record_bag.launch.py
```

默认保存到 `data/bags/mapping_年月日_时分秒/`，也可以指定尚不存在的输出目录：

```bash
ros2 launch ./launch/record_bag.launch.py output:=/path/to/my_bag
```

录制 `/registered_scan`、`/odometry`、`/tf_static`，使用 SQLite3 格式；为 `/tf_static` 配置了 transient-local QoS，以接收录制启动前已发布且仍由广播器保留的静态变换。按 **Ctrl+C** 停止并等待保存完成，再运行 `./scripts/bag_to_pcd.sh <录包目录>` 转换；直接运行原 Python 工具时才需填写其 `BAG_PATH`。

录制 launch 只保存已有话题，不启动建图节点。当前转换脚本要求点云和里程计的 `header.stamp` 完全一致，点云位于 `odom` 坐标系，里程计为 `odom → gimbal_yaw`，静态 TF 中包含 `gimbal_yaw → front_mid360`。

`cleanup` 从 GPL-2.0-only 的 `z-localization` 提取，其许可见 [cleanup/LICENSE](src/cleanup/LICENSE) 和 [cleanup/NOTICE](src/cleanup/NOTICE)。`pcd2pgm` 沿用上游 Apache-2.0 许可，见 [pcd2pgm/LICENSE](src/pcd2pgm/LICENSE)。
