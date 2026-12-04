# cleanup

从 `z-localization/src/backend/tools/cleanup` 提取的离线动态点云清理包。使用多帧扫描的自由空间与可见性证据，清除移动物体在地图中留下的残影；保留证据不足的点。算法、默认参数及原有几何回归沿用原项目。

包提供 C++ 库 `cleanup::cleanup` 和命令行工具 `clean_map_bundle`，支持 ROS 2 / colcon 和普通 CMake。运行不需要 ROS 节点，不依赖 `backend`、GTSAM、前端或定位接口。全部扫描会载入内存，地图较大时需留足内存。

## 构建

Ubuntu / ROS 2 Humble 环境需要 C++17、CMake、Eigen3、PCL（common/io/filters）和 TBB。测试另外需要 GTest 和 Python 3。

```bash
sudo apt install libeigen3-dev libpcl-dev libtbb-dev libgtest-dev
source /opt/ros/humble/setup.bash
cd /home/zmy/ROS2-Mapping-Toolkit
colcon build --packages-select cleanup --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --packages-select cleanup
colcon test-result --verbose
source install/setup.bash
```

不使用 ROS 时：

```bash
cmake -S cleanup -B build/cleanup-standalone -DCLEANUP_WITH_ROS=OFF -DBUILD_TESTING=ON
cmake --build build/cleanup-standalone -j4
ctest --test-dir build/cleanup-standalone --output-on-failure
# 直接运行 build/cleanup-standalone/clean_map_bundle
```

## 清理原项目的关键帧地图

```bash
ros2 run cleanup clean_map_bundle \
  --in /path/to/raw_bundle \
  --out /path/to/clean_bundle \
  --lidar-origin 0 0 0
```

输入目录包含 `keyframes.txt` 和 `clouds/000000.pcd`、`000001.pcd` 等逐帧局部点云。索引从 0 连续编号，行格式与原项目一致：

```text
# backend_map 1
# index timestamp tx ty tz qx qy qz qw
0 123.45 0 0 0 0 0 0 1
```

位姿是 **局部点云坐标系到地图坐标系** 的变换。`--lidar-origin` 是激光发射原点在该局部坐标系内的位置；若点云位于机体坐标系，须填写真实外参平移。

## 清理 bag_to_pcd 输出

工具库的 `tools/bag_to_pcd` 输出 `data/<run>/pcd/*.pcd`：点已在世界坐标系，PCD 的 `VIEWPOINT` 保存传感器到世界的位姿。使用：

```bash
ros2 run cleanup clean_map_bundle \
  --in /home/zmy/ROS2-Mapping-Toolkit/data/new_run \
  --out /home/zmy/ROS2-Mapping-Toolkit/data/new_run_clean \
  --pcd-frame world
```

也可以将 `--in` 直接指向 `pcd/`。程序依据 `VIEWPOINT` 把世界点还原到传感器局部坐标系，再进行清理；此模式通常保持 `--lidar-origin 0 0 0`。

对于本身就在传感器局部坐标系的逐帧 PCD，使用 `--pcd-frame sensor`。两种模式都要求每帧具有真实的 `VIEWPOINT tx ty tz qw qx qy qz`，按文件名字典序读取（建议六位补零编号）。PCD 模式用帧序号记录时间戳，不读取 `conversion.json`。只有一张融合 PCD 无法恢复多帧自由空间观测，不能用于此算法。

输入 PCD 支持 float32 XYZ 和可选 float32 intensity；缺少 intensity 时补 0，其他字段不导出。空帧、无效位姿和非有限 XYZ 会报错。

## 输出与参数

输出目录须不存在或为空，并位于输入目录外；失败时清理暂存目录，输入文件保持只读。输出包含：

- `clouds/`：清理后的局部 XYZI 点云，保留原始点坐标和强度，不降采样。
- `keyframes.txt`：对应位姿与时间戳；删除空帧后重新连续编号。
- `map.pcd`：按各帧位姿融合的世界坐标点云，可单独降采样。
- `cleanup.txt`：配置、耗时、点数统计和输出帧到输入帧的索引映射。

独立包输出的是几何地图包，不复制或生成 Scan Context / G-PROBE 描述子。若用于原定位系统，需根据清理后的几何重新生成所选描述子；直接复制旧描述子会导致几何与索引不一致。

| 参数 | 默认值 | 含义 / 范围 |
| --- | --- | --- |
| `--in` / `--input` | 必填 | 输入地图包或逐帧 PCD 目录 |
| `--out` / `--output` | 必填 | 输出目录 |
| `--pcd-frame` | 不设置 | `world` 或 `sensor`；不设置时读取关键帧地图包 |
| `--lidar-origin` | `0 0 0` | 局部点云坐标系内的雷达原点，单位 m |
| `--voxel-resolution` | `0.2` | 自由体素边长，`[0.05, 2]` m |
| `--raycast-range` | `20` | 自由证据射线长度，`[voxel-resolution, 200]` m；不裁剪输出 |
| `--free-observations` | `3` | 自由空间确认帧数，`[1, 1000]` |
| `--threads` | `4` | CPU 线程数，`[1, 32]` |
| `--map-voxel` | `0.15` | 全局地图降采样边长，m；`0` 保留全部点 |

## C++ 接口

```cmake
find_package(cleanup REQUIRED)
target_link_libraries(your_target PRIVATE cleanup::cleanup)
```

```cpp
#include <cleanup/cleanup.hpp>
#include <cleanup/io.hpp>

auto frames = cleanup::loadBundle("/path/to/raw_bundle");
cleanup::Config config;
config.threads = 4;
auto result = cleanup::cleanFrames(frames, config);
// result.frames 保留清理后的点；result.source_indices 记录原关键帧编号。
```

`Keyframe::cloud` 是只读 `pcl::PointCloud<pcl::PointXYZI>` 共享指针；`optimized_pose` 表示局部到世界的变换。算法不修改输入，输出保留 timestamp、epoch、odom_pose 和 optimized_pose。

本包保留原代码的 GPL-2.0-only 许可和 FreeDOM 来源声明，详见 [LICENSE](LICENSE) 与 [NOTICE](NOTICE)。
