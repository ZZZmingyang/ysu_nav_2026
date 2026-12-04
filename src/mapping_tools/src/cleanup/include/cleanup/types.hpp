#pragma once

#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <cstdint>

namespace cleanup {
using PointType = pcl::PointXYZI;
using Cloud = pcl::PointCloud<PointType>;

/// 点云位于传感器（或机体）局部坐标系，optimized_pose 将其变换到地图坐标系。
/// 清理过程只读输入，输出保留各点的 XYZ、intensity 及帧元数据。
struct Keyframe {
    int index = -1;
    std::uint64_t epoch = 0;
    double timestamp = 0;
    Eigen::Matrix4d odom_pose = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d optimized_pose = Eigen::Matrix4d::Identity();
    Cloud::ConstPtr cloud;
};
}  // namespace cleanup
