#include <rclcpp/rclcpp.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include <livox_ros_driver2/msg/custom_msg.hpp>

#include "mid360_agras/pack.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace {

class Driver : public rclcpp::Node {
 public:
  Driver() : rclcpp::Node("mid360_agras_driver") {
    rcl_interfaces::msg::ParameterDescriptor startup;
    startup.read_only = true;
    const auto requested_format = declare_parameter<int64_t>("xfer_format", 0, startup);
    const auto requested_freq = declare_parameter<double>("publish_freq", 20.0, startup);
    frame_id_ = declare_parameter<std::string>("frame_id", "livox_frame", startup);
    auto lidar_topic = declare_parameter<std::string>("lidar_topic", "livox/lidar", startup);
    auto imu_topic = declare_parameter<std::string>("imu_topic", "livox/imu", startup);
    const auto multi_topic = declare_parameter<int64_t>("multi_topic", 0, startup);
    const auto data_src = declare_parameter<int64_t>("data_src", 0, startup);
    const auto output_type = declare_parameter<int64_t>("output_data_type", 0, startup);
    timestamp_source_ = declare_parameter<std::string>("timestamp_source", "host", startup);
    imu_frame_id_ = declare_parameter<std::string>("imu_frame_id", "livox_frame", startup);

    mid360_agras::Options options;
    options.lidar_ip = declare_parameter<std::string>("lidar_ip", "192.168.1.10", startup);
    options.host_ip = declare_parameter<std::string>("host_ip", "192.168.1.20", startup);
    options.cmd_port = readPort("cmd_port", 60000, startup);
    options.point_port = readPort("point_port", 60001, startup);
    options.imu_port = readPort("imu_port", 60003, startup);
    options.discover_port = readPort("discover_port", 50000, startup);
    options.fov_start_deg = declare_parameter<int>("fov_start", 0, startup);
    options.fov_stop_deg = declare_parameter<int>("fov_stop", 360, startup);
    options.passive = declare_parameter<bool>("passive", false, startup);
    options.auto_sampling = declare_parameter<bool>("auto_sampling", true, startup);
    options.configure_dest = declare_parameter<bool>("configure_dest", false, startup);
    options.publish_fill = declare_parameter<bool>("publish_fill", false, startup);
    options.standby_on_exit = declare_parameter<bool>("standby_on_exit", true, startup);
    options.max_range_m = declare_parameter<double>("max_range", 80.0, startup);
    options.line_num = declare_parameter<int>("line_num", mid360_agras::kLineNumberMid360, startup);
    options.discover_sec = declare_parameter<double>("discover_sec", 1.0, startup);

    if (!std::isfinite(requested_freq)) {
      RCLCPP_ERROR(get_logger(), "publish_freq 必须是有限数值");
      return;
    }
    if ((requested_format != 0 && requested_format != 1) || multi_topic < 0 || multi_topic > 1 ||
        data_src != 0 || output_type != 0 || options.line_num != mid360_agras::kLineNumberMid360 ||
        (timestamp_source_ != "host" && timestamp_source_ != "device")) {
      RCLCPP_ERROR(get_logger(), "需要 xfer_format=0/1、multi_topic=0/1、data_src=0、"
                   "output_data_type=0、line_num=4、timestamp_source=host/device");
      return;
    }
    uint8_t lidar_ip[4] = {};
    uint8_t host_ip[4] = {};
    if (!mid360_agras::parseIpv4(options.lidar_ip, lidar_ip) ||
        !mid360_agras::parseIpv4(options.host_ip, host_ip)) {
      RCLCPP_ERROR(get_logger(), "lidar_ip 和 host_ip 必须是 IPv4 地址");
      return;
    }
    if (!options.cmd_port || !options.point_port || !options.imu_port || !options.discover_port) {
      return;
    }

    const double publish_freq = std::clamp(requested_freq, 0.5, 100.0);
    options.timestamp_source = timestamp_source_ == "host" ?
        mid360_agras::TimestampSource::Host : mid360_agras::TimestampSource::Device;
    options.cloud_period_ns = static_cast<uint64_t>(1e9 / publish_freq);
    // The official SDK uses sin_addr.s_addr as the handle on Humble (little-endian).
    lidar_id_ = lidar_ip[0];
    lidar_ip_ = options.lidar_ip;
    if (multi_topic == 1) {
      std::string suffix = "_" + lidar_ip_;
      std::replace(suffix.begin(), suffix.end(), '.', '_');
      lidar_topic += suffix;
      imu_topic += suffix;
    }
    if (get_node_topics_interface()->resolve_topic_name(lidar_topic) ==
        get_node_topics_interface()->resolve_topic_name(imu_topic)) {
      RCLCPP_ERROR(get_logger(), "点云和 IMU 需要不同的话题");
      return;
    }

    const size_t depth = multi_topic == 0 ? 256 : 64;
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(depth));
    if (requested_format == 1) {
      custom_pub_ = create_publisher<livox_ros_driver2::msg::CustomMsg>(lidar_topic, qos);
    } else {
      cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(lidar_topic, qos);
    }
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(imu_topic, qos);
    diagnostics_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("diagnostics", 10);
    RCLCPP_INFO(get_logger(), "时间源 %s，点云 %.3f Hz，QoS 深度 %zu",
                timestamp_source_.c_str(), publish_freq, depth);

    std::string error;
    if (!session_.start(options, error)) {
      RCLCPP_ERROR(get_logger(), "%s", error.c_str());
      return;
    }
    RCLCPP_INFO(get_logger(), "%s", session_.summary().c_str());
    ok_ = true;
    // UDP arrivals have already produced complete frames. This timer only transfers them to ROS.
    cloud_timer_ = create_wall_timer(std::chrono::milliseconds(2), std::bind(&Driver::publishFrames, this));
    stat_timer_ = create_wall_timer(std::chrono::seconds(1), std::bind(&Driver::publishDiagnostics, this));
    imu_timer_ = create_wall_timer(std::chrono::milliseconds(5), std::bind(&Driver::publishImu, this));
  }

  bool ok() const { return ok_; }

 private:
  uint16_t readPort(const char* name, int fallback, const rcl_interfaces::msg::ParameterDescriptor& descriptor) {
    const auto value = declare_parameter<int64_t>(name, fallback, descriptor);
    if (value < 1 || value > 65535) {
      RCLCPP_ERROR(get_logger(), "%s 必须在 1 到 65535 之间", name);
      return 0;
    }
    return static_cast<uint16_t>(value);
  }

  void publishFrames() {
    std::vector<std::vector<mid360_agras::CloudPoint>> frames;
    session_.takeFrames(frames);
    for (const auto& frame : frames) {
      if (custom_pub_) {
        publishCustomCloud(frame);
      } else {
        publishPointCloud2(frame);
      }
    }
  }

  void publishCustomCloud(const std::vector<mid360_agras::CloudPoint>& points) {
    // The receiver queues nonempty frames, sorted by time.
    const uint64_t base = points.front().time_ns;
    if (points.back().time_ns - base > std::numeric_limits<uint32_t>::max()) {
      ++invalid_offset_frames_;
      return;
    }
    livox_ros_driver2::msg::CustomMsg msg;
    msg.header.frame_id = frame_id_;
    msg.header.stamp = rclcpp::Time(static_cast<int64_t>(base));
    msg.timebase = base;
    msg.point_num = static_cast<uint32_t>(points.size());
    msg.lidar_id = lidar_id_;
    msg.points.resize(points.size());
    for (size_t i = 0; i < points.size(); ++i) {
      const auto& source = points[i];
      auto& point = msg.points[i];
      point.offset_time = static_cast<uint32_t>(source.time_ns - base);
      point.x = source.x;
      point.y = source.y;
      point.z = source.z;
      point.reflectivity = source.reflectivity;
      point.tag = source.tag;
      point.line = source.line;
    }
    custom_pub_->publish(msg);
  }

  void publishPointCloud2(const std::vector<mid360_agras::CloudPoint>& points) {
    std::vector<mid360_agras::LivoxPointXyzrtlt> packed;
    const uint64_t base = mid360_agras::packLivoxPoints(points, packed);
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = frame_id_;
    cloud.header.stamp = rclcpp::Time(static_cast<int64_t>(base));
    cloud.height = 1;
    cloud.width = static_cast<uint32_t>(packed.size());
    cloud.fields.resize(7);
    const auto field = [&](size_t index, const char* name, uint32_t offset, uint8_t datatype) {
      cloud.fields[index].name = name;
      cloud.fields[index].offset = offset;
      cloud.fields[index].datatype = datatype;
      cloud.fields[index].count = 1;
    };
    field(0, "x", 0, sensor_msgs::msg::PointField::FLOAT32);
    field(1, "y", 4, sensor_msgs::msg::PointField::FLOAT32);
    field(2, "z", 8, sensor_msgs::msg::PointField::FLOAT32);
    field(3, "intensity", 12, sensor_msgs::msg::PointField::FLOAT32);
    field(4, "tag", 16, sensor_msgs::msg::PointField::UINT8);
    field(5, "line", 17, sensor_msgs::msg::PointField::UINT8);
    field(6, "timestamp", 18, sensor_msgs::msg::PointField::FLOAT64);
    cloud.is_bigendian = false;
    cloud.point_step = sizeof(mid360_agras::LivoxPointXyzrtlt);
    cloud.row_step = cloud.width * cloud.point_step;
    cloud.is_dense = true;
    cloud.data.resize(packed.size() * sizeof(mid360_agras::LivoxPointXyzrtlt));
    if (!packed.empty()) {
      std::memcpy(cloud.data.data(), packed.data(), cloud.data.size());
    }
    cloud_pub_->publish(cloud);
  }

  void publishImu() {
    std::vector<mid360_agras::ImuSample> samples;
    session_.takeImu(samples);
    for (const mid360_agras::ImuSample& sample : samples) {
      sensor_msgs::msg::Imu msg;
      msg.header.frame_id = imu_frame_id_;
      msg.header.stamp = rclcpp::Time(static_cast<int64_t>(sample.time_ns));
      msg.orientation_covariance[0] = -1.0;
      msg.angular_velocity.x = sample.gyro_x;
      msg.angular_velocity.y = sample.gyro_y;
      msg.angular_velocity.z = sample.gyro_z;
      msg.linear_acceleration.x = sample.acc_x;
      msg.linear_acceleration.y = sample.acc_y;
      msg.linear_acceleration.z = sample.acc_z;
      imu_pub_->publish(msg);
    }
  }

  void publishDiagnostics() {
    using diagnostic_msgs::msg::DiagnosticStatus;
    const auto stats = session_.stats();
    const auto quality = session_.compatibilityStats();
    diagnostic_msgs::msg::DiagnosticArray message;
    message.header.stamp = diagnostic_clock_.now();
    const auto status = [&](const std::string& name) -> DiagnosticStatus& {
      auto& item = message.status.emplace_back();
      item.name = std::string(get_fully_qualified_name()) + ": " + name;
      item.hardware_id = lidar_ip_;
      item.level = DiagnosticStatus::OK;
      item.message = "数据流正常";
      return item;
    };
    const auto add = [](DiagnosticStatus& item, const std::string& key, const auto& value) {
      auto& entry = item.values.emplace_back();
      entry.key = key;
      std::ostringstream text;
      text << value;
      entry.value = text.str();
    };
    const auto add_clock = [&](DiagnosticStatus& item, const std::string& stream, const auto& clock) {
      add(item, stream + ".time_type", clock.time_type);
      add(item, stream + ".raw_timestamp_ns", clock.raw_timestamp_ns);
      add(item, stream + ".invalid_or_unsynchronized", clock.invalid);
      add(item, stream + ".out_of_order", clock.out_of_order);
      add(item, stream + ".jumps", clock.jumps);
    };

    auto& clock = status("timestamps");
    add(clock, "timestamp_source", timestamp_source_);
    add(clock, "dropped_timestamp_packets", quality.dropped_timestamp_packets);
    add_clock(clock, "pointcloud", quality.point_clock);
    add_clock(clock, "imu", quality.imu_clock);
    if (!quality.clock_fault.empty()) {
      clock.level = DiagnosticStatus::ERROR;
      clock.message = quality.clock_fault + "，输出已暂停，恢复时钟后重启节点";
      RCLCPP_ERROR_THROTTLE(get_logger(), steady_clock_, 5000, "%s", clock.message.c_str());
    } else if (!quality.clock_ready) {
      clock.level = DiagnosticStatus::WARN;
      clock.message = "等待点云和 IMU 设备时间校验通过";
    } else if (timestamp_source_ == "host") {
      clock.message = "点云和 IMU 使用主机收包时间，设备时间仅供诊断";
      if (quality.point_clock.invalid || quality.imu_clock.invalid ||
          quality.point_clock.jumps || quality.imu_clock.jumps ||
          quality.point_clock.out_of_order || quality.imu_clock.out_of_order) {
        clock.level = DiagnosticStatus::WARN;
      }
    } else if (quality.dropped_timestamp_packets != last_quality_.dropped_timestamp_packets) {
      clock.level = DiagnosticStatus::WARN;
      clock.message = "已拒收时间不合格或乱序的数据包";
    }

    auto& cloud = status("pointcloud");
    add(cloud, "packets", stats.point_packets);
    add(cloud, "estimated_lost_packets", stats.lost_point_packets);
    add(cloud, "filtered_fill", stats.points_fill);
    add(cloud, "filtered_fov", stats.points_fov);
    add(cloud, "filtered_range", stats.points_range);
    add(cloud, "dropped_late_points", quality.dropped_late_points);
    add(cloud, "dropped_cloud_points", quality.dropped_cloud_points);
    add(cloud, "invalid_offset_frames", invalid_offset_frames_);
    if (invalid_offset_frames_ != last_invalid_offset_frames_) {
      cloud.level = DiagnosticStatus::ERROR;
      cloud.message = "点云帧跨度超出 offset_time 范围，已丢弃";
    } else if (stats.point_packets == last_stats_.point_packets) {
      cloud.level = DiagnosticStatus::WARN;
      cloud.message = "最近一秒未收到点云包";
    } else if (quality.dropped_late_points != last_quality_.dropped_late_points ||
               quality.dropped_cloud_points != last_quality_.dropped_cloud_points) {
      cloud.level = DiagnosticStatus::WARN;
      cloud.message = "点云时间重叠或队列丢弃";
    }

    auto& imu = status("imu");
    add(imu, "packets", stats.imu_packets);
    add(imu, "estimated_lost_packets", stats.lost_imu_packets);
    add(imu, "dropped_imu_samples", quality.dropped_imu_samples);
    add(imu, "invalid_imu_samples", quality.invalid_imu_samples);
    add(imu, "consecutive_identical_samples", quality.repeated_imu_samples);
    add(imu, "peak_abs_gyro_raw", quality.peak_gyro);
    add(imu, "peak_abs_acceleration_raw", quality.peak_acceleration);
    if (quality.invalid_imu_samples != last_quality_.invalid_imu_samples) {
      imu.level = DiagnosticStatus::ERROR;
      imu.message = "已拒发包含 NaN 或 Inf 的 IMU 样本";
    } else if (stats.imu_packets == last_stats_.imu_packets) {
      imu.level = DiagnosticStatus::WARN;
      imu.message = "最近一秒未收到 IMU 包";
    } else if (quality.dropped_imu_samples != last_quality_.dropped_imu_samples) {
      imu.level = DiagnosticStatus::WARN;
      imu.message = "IMU 队列丢弃样本";
    } else if (quality.repeated_imu_samples >= 32) {
      imu.level = DiagnosticStatus::WARN;
      imu.message = "IMU 六轴数据连续重复";
    }
    if (imu.level != DiagnosticStatus::OK) {
      RCLCPP_WARN_THROTTLE(get_logger(), steady_clock_, 5000, "%s", imu.message.c_str());
    }
    diagnostics_pub_->publish(message);
    last_stats_ = stats;
    last_quality_ = quality;
    last_invalid_offset_frames_ = invalid_offset_frames_;
  }

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<livox_ros_driver2::msg::CustomMsg>::SharedPtr custom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  rclcpp::TimerBase::SharedPtr cloud_timer_;
  rclcpp::TimerBase::SharedPtr imu_timer_;
  rclcpp::TimerBase::SharedPtr stat_timer_;
  mid360_agras::LidarSession session_;
  mid360_agras::Stats last_stats_;
  mid360_agras::CompatibilityStats last_quality_;
  rclcpp::Clock diagnostic_clock_{RCL_SYSTEM_TIME};
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
  std::string frame_id_;
  std::string imu_frame_id_;
  std::string lidar_ip_;
  std::string timestamp_source_;
  uint64_t invalid_offset_frames_ = 0;
  uint64_t last_invalid_offset_frames_ = 0;
  uint8_t lidar_id_ = 0;
  bool ok_ = false;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Driver>();
  if (!node->ok()) {
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
