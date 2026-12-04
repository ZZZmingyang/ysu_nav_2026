#pragma once

#include <string>
#include <vector>

#include "cleanup/types.hpp"

namespace cleanup {
enum class PcdFrame { Sensor, World };

/// 读取 z-localization 的 keyframes.txt 和 clouds/，不依赖其 backend 库。
std::vector<Keyframe> loadBundle(const std::string& directory);
/// 按文件名字典序读取逐帧 PCD；VIEWPOINT 必须是每帧传感器到世界的位姿。
/// 支持直接传入 pcd/ 或其父目录。没有真实时间戳时用帧序号作为 timestamp。
std::vector<Keyframe> loadPcdSequence(const std::string& directory, PcdFrame coordinates);
/// 保存几何地图包（keyframes.txt、clouds/、map.pcd），不生成定位描述子。
/// 调用者负责输出目录事务；map_voxel 为 0 时不降采样全局图。
void writeBundle(const std::string& directory, const std::vector<Keyframe>& frames,
                 double map_voxel);
/// 拒绝与输入重合或位于输入目录内的输出路径，包括符号链接别名。
void validateOutputLocation(const std::string& input, const std::string& output);
}  // namespace cleanup
