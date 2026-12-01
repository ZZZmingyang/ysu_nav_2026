# Agras MID360 驱动来源

本目录固定使用 [tungchiahui/mid360-agras-ros 的 433f2e3](https://github.com/tungchiahui/mid360-agras-ros/commit/433f2e39c5cba84e114a9e041aeb46dfa2910702) 中的 ROS 2 主驱动和共用协议源码。驱动使用本工作区的 `livox_ros_driver2` 消息类型，普通 `git clone` 即可取得构建所需的 Agras 源码。

从该提交复制了 `src/mid360-agras-ros/common/` 和 `src/mid360-agras-ros/mid360_agras_driver/` 及旧启动别名包，源码和包内原作者说明沿用上游。升级时同步这两个目录，并复测协议及 ROS 2 接口。

ROS 2 Launch 的 `shutdown_on_exit` 参数来自 [上游 f590c42](https://github.com/tungchiahui/mid360-agras-ros/commit/f590c42143aa5a8f6884d8f3fa2c0f71384371f2)。哨兵实车入口关闭联动退出，使 `auto` 模式在 Agras 进程退出后仍能使用主雷达点云。

PTP、双雷达融合及启动示例见 [dual_lidar_fusion](../dual_lidar_fusion/README.md)。
