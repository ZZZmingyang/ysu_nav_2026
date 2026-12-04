#include "cleanup/io.hpp"

#include <pcl/common/transforms.h>
#include <pcl/conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>

#include "directory.hpp"

namespace cleanup {
namespace {
namespace fs = std::filesystem;

std::string cloudName(int index) {
    std::ostringstream name;
    name << std::setfill('0') << std::setw(6) << index << ".pcd";
    return name.str();
}

Eigen::Matrix4d makePose(const Eigen::Vector3d& position, Eigen::Quaterniond rotation) {
    if (!position.allFinite() || !rotation.coeffs().allFinite() ||
        !std::isfinite(rotation.norm()) || rotation.squaredNorm() <= 1e-12)
        throw std::runtime_error("invalid sensor pose");
    Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
    pose.block<3, 3>(0, 0) = rotation.normalized().toRotationMatrix();
    pose.block<3, 1>(0, 3) = position;
    return pose;
}

Cloud::Ptr readCloud(const fs::path& path, Eigen::Matrix4d* viewpoint = nullptr) {
    pcl::PCLPointCloud2 data;
    Eigen::Vector4f origin;
    Eigen::Quaternionf orientation;
    int version = 0;
    if (pcl::PCDReader().read(path.string(), data, origin, orientation, version) < 0)
        throw std::runtime_error("cannot read PCD: " + path.string());
    for (const std::string name : {"x", "y", "z"}) {
        const auto field = std::find_if(data.fields.begin(), data.fields.end(),
                                       [&](const auto& value) { return value.name == name; });
        if (field == data.fields.end() || field->datatype != pcl::PCLPointField::FLOAT32 ||
            field->count != 1)
            throw std::runtime_error("PCD requires float32 XYZ fields: " + path.string());
    }
    auto cloud = Cloud::Ptr(new Cloud);
    const auto intensity = std::find_if(data.fields.begin(), data.fields.end(),
                                      [](const auto& field) { return field.name == "intensity"; });
    if (intensity == data.fields.end()) {
        pcl::PointCloud<pcl::PointXYZ> xyz;
        pcl::fromPCLPointCloud2(data, xyz);
        cloud->reserve(xyz.size());
        for (const auto& point : xyz) {
            PointType value;
            value.x = point.x;
            value.y = point.y;
            value.z = point.z;
            value.intensity = 0;
            cloud->push_back(value);
        }
    } else {
        if (intensity->datatype != pcl::PCLPointField::FLOAT32 || intensity->count != 1)
            throw std::runtime_error("PCD intensity must be float32: " + path.string());
        pcl::fromPCLPointCloud2(data, *cloud);
    }
    if (cloud->empty())
        throw std::runtime_error("empty PCD: " + path.string());
    for (const auto& point : *cloud)
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
            throw std::runtime_error("non-finite XYZ in PCD: " + path.string());
    if (viewpoint) {
        std::ifstream header(path, std::ios::binary);
        bool has_viewpoint = false;
        std::string line;
        while (std::getline(header, line)) {
            std::istringstream fields(line);
            std::string key;
            fields >> key;
            if (key == "DATA")
                break;
            if (key == "VIEWPOINT")
                has_viewpoint = true;
        }
        if (!has_viewpoint)
            throw std::runtime_error("PCD sequence requires sensor VIEWPOINT: " + path.string());
        *viewpoint = makePose(origin.head<3>().cast<double>(), orientation.cast<double>());
    }
    return cloud;
}
}  // namespace

std::vector<Keyframe> loadBundle(const std::string& directory) {
    std::ifstream input(fs::path(directory) / "keyframes.txt");
    if (!input)
        throw std::runtime_error("cannot open keyframes.txt; use --pcd-frame for PCD sequences");
    std::vector<Keyframe> frames;
    std::string line;
    while (std::getline(input, line)) {
        const auto first = line.find_first_not_of(" \t\r");
        if (first == std::string::npos)
            continue;
        if (line[first] == '#') {
            if (line.compare(first, 13, "# backend_map") == 0) {
                std::istringstream fields(line.substr(first + 13));
                int version = 0;
                if (!(fields >> version) || version != 1)
                    throw std::runtime_error("unsupported map version");
            }
            continue;
        }
        Keyframe frame;
        Eigen::Vector3d position;
        double qx, qy, qz, qw;
        std::istringstream fields(line);
        if (!(fields >> frame.index >> frame.timestamp >> position.x() >> position.y() >>
              position.z() >> qx >> qy >> qz >> qw))
            throw std::runtime_error("malformed keyframe row");
        std::string extra;
        if ((fields >> extra) || frame.index < 0 || !std::isfinite(frame.timestamp))
            throw std::runtime_error("invalid keyframe row");
        frame.optimized_pose = makePose(position, Eigen::Quaterniond(qw, qx, qy, qz));
        frame.odom_pose = frame.optimized_pose;
        frames.push_back(frame);
    }
    if (input.bad() || frames.empty())
        throw std::runtime_error("unreadable or empty keyframe index");
    std::sort(frames.begin(), frames.end(),
              [](const auto& left, const auto& right) { return left.index < right.index; });
    for (std::size_t i = 0; i < frames.size(); ++i) {
        if (frames[i].index != static_cast<int>(i))
            throw std::runtime_error("keyframe indices must be contiguous and start at zero");
        frames[i].cloud = readCloud(fs::path(directory) / "clouds" / cloudName(frames[i].index));
    }
    return frames;
}

std::vector<Keyframe> loadPcdSequence(const std::string& directory, PcdFrame coordinates) {
    fs::path root(directory);
    if (fs::is_directory(root / "pcd"))
        root /= "pcd";
    std::vector<fs::path> paths;
    for (const auto& entry : fs::directory_iterator(root))
        if (entry.is_regular_file() && entry.path().extension() == ".pcd")
            paths.push_back(entry.path());
    std::sort(paths.begin(), paths.end());
    if (paths.empty() || paths.size() >= static_cast<std::size_t>(std::numeric_limits<int>::max()))
        throw std::runtime_error("a nonempty, bounded PCD sequence is required");
    std::vector<Keyframe> frames;
    frames.reserve(paths.size());
    for (const auto& path : paths) {
        Keyframe frame;
        frame.index = static_cast<int>(frames.size());
        frame.timestamp = frame.index;
        auto cloud = readCloud(path, &frame.optimized_pose);
        frame.odom_pose = frame.optimized_pose;
        if (coordinates == PcdFrame::World) {
            const Eigen::Matrix4d inverse = frame.optimized_pose.inverse();
            pcl::transformPointCloud(*cloud, *cloud, inverse);
        }
        frame.cloud = std::move(cloud);
        frames.push_back(std::move(frame));
    }
    return frames;
}

void writeBundle(const std::string& directory, const std::vector<Keyframe>& frames,
                 double map_voxel) {
    if (frames.empty() || !std::isfinite(map_voxel) || map_voxel < 0 ||
        map_voxel > std::numeric_limits<float>::max())
        throw std::invalid_argument("nonempty frames and finite, nonnegative map voxel required");
    fs::create_directories(fs::path(directory) / "clouds");
    std::ofstream index(fs::path(directory) / "keyframes.txt");
    index << "# backend_map 1\n# index timestamp tx ty tz qx qy qz qw\n" << std::setprecision(17);
    auto global = Cloud::Ptr(new Cloud);
    for (std::size_t i = 0; i < frames.size(); ++i) {
        const auto& frame = frames[i];
        if (frame.index != static_cast<int>(i) || !frame.cloud || frame.cloud->empty())
            throw std::runtime_error("invalid output keyframe");
        const Eigen::Quaterniond rotation(frame.optimized_pose.block<3, 3>(0, 0));
        const Eigen::Vector3d position = frame.optimized_pose.block<3, 1>(0, 3);
        index << frame.index << ' ' << frame.timestamp << ' ' << position.x() << ' '
              << position.y() << ' ' << position.z() << ' ' << rotation.x() << ' '
              << rotation.y() << ' ' << rotation.z() << ' ' << rotation.w() << '\n';
        const auto path = fs::path(directory) / "clouds" / cloudName(frame.index);
        if (pcl::io::savePCDFileBinary(path.string(), *frame.cloud) != 0)
            throw std::runtime_error("cannot write PCD: " + path.string());
        Cloud transformed;
        pcl::transformPointCloud(*frame.cloud, transformed, frame.optimized_pose);
        *global += transformed;
    }
    index.close();
    if (!index)
        throw std::runtime_error("cannot write keyframes.txt");
    if (map_voxel > 0) {
        pcl::VoxelGrid<PointType> filter;
        filter.setInputCloud(global);
        const auto leaf = static_cast<float>(map_voxel);
        if (leaf == 0)
            throw std::invalid_argument("map voxel is too small for float32");
        filter.setLeafSize(leaf, leaf, leaf);
        Cloud reduced;
        filter.filter(reduced);
        *global = std::move(reduced);
    }
    if (pcl::io::savePCDFileBinary((fs::path(directory) / "map.pcd").string(), *global) != 0)
        throw std::runtime_error("cannot write map.pcd");
}

void validateOutputLocation(const std::string& input, const std::string& output) {
    if (input.empty() || output.empty())
        throw std::invalid_argument("input and output paths must be nonempty");
    const auto source = normalizedAbsolutePath(input);
    const auto target = normalizedAbsolutePath(output);
    const auto relative = target.lexically_relative(source);
    if (source == target || (!relative.empty() && *relative.begin() != ".."))
        throw std::invalid_argument("output must be outside the input directory");
}
}  // namespace cleanup
