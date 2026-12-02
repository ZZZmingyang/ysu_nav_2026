// SPDX-License-Identifier: Apache-2.0
// Adapted from the sim-dual-mid360 Gazebo snapshot adapter. This fixture consumes
// simultaneous renders, so it does not synthesize per-point acquisition times.
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

using Cloud = sensor_msgs::msg::PointCloud2;
using Field = sensor_msgs::msg::PointField;
struct Point { float x, y, z; };

uint32_t coordinate_offset(const Cloud & cloud, const std::string & name)
{
  for (const auto & field : cloud.fields) {
    if (field.name == name && field.datatype == Field::FLOAT32 && field.count == 1 &&
        static_cast<uint64_t>(field.offset) + sizeof(float) <= cloud.point_step) {
      return field.offset;
    }
  }
  throw std::invalid_argument("Invalid Gazebo coordinate field " + name);
}

void append_snapshot(const Cloud & cloud, const std::string & frame, float height,
                     std::vector<Point> & points)
{
  const uint16_t native_order = 1;
  const bool big_endian = *reinterpret_cast<const uint8_t *>(&native_order) == 0;
  if (cloud.header.frame_id != frame || cloud.is_bigendian != big_endian ||
      static_cast<uint64_t>(cloud.width) * cloud.point_step > cloud.row_step ||
      static_cast<uint64_t>(cloud.height) * cloud.row_step != cloud.data.size()) {
    throw std::invalid_argument("Invalid Gazebo frame or point layout for " + frame);
  }
  const auto x = coordinate_offset(cloud, "x");
  const auto y = coordinate_offset(cloud, "y");
  const auto z = coordinate_offset(cloud, "z");
  for (uint32_t row = 0; row < cloud.height; ++row) {
    for (uint32_t col = 0; col < cloud.width; ++col) {
      const auto * data = cloud.data.data() + static_cast<size_t>(row) * cloud.row_step +
        static_cast<size_t>(col) * cloud.point_step;
      Point p;
      std::memcpy(&p.x, data + x, sizeof(float));
      std::memcpy(&p.y, data + y, sizeof(float));
      std::memcpy(&p.z, data + z, sizeof(float));
      if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
        p.z += height;
        points.push_back(p);
      }
    }
  }
}

class CartSnapshot : public rclcpp::Node
{
public:
  CartSnapshot() : Node("cart_snapshot")
  {
    upper_height_ = declare_parameter<double>("upper_height");
    lower_height_ = declare_parameter<double>("lower_height");
    const auto mode = declare_parameter<std::string>("mode", "single");
    output_ = create_publisher<Cloud>("/bench/observations", rclcpp::SensorDataQoS());
    upper_.subscribe(this, "/bench/upper/points", rmw_qos_profile_sensor_data);
    if (mode == "dual") {
      lower_.subscribe(this, "/bench/lower/points", rmw_qos_profile_sensor_data);
      pairs_ = std::make_shared<Sync>(upper_, lower_, 8);
      pairs_->registerCallback(std::bind(&CartSnapshot::publish, this,
                                         std::placeholders::_1, std::placeholders::_2));
    } else if (mode == "single") {
      upper_.registerCallback([this](const Cloud::ConstSharedPtr & a) { publish(a, nullptr); });
    } else {
      throw std::invalid_argument("Unknown cart mode " + mode);
    }
  }

private:
  void publish(const Cloud::ConstSharedPtr & upper, const Cloud::ConstSharedPtr & lower)
  {
    std::vector<Point> points;
    try {
      append_snapshot(*upper, "upper", upper_height_, points);
      if (lower) {
        append_snapshot(*lower, "lower", lower_height_, points);
      }
    } catch (const std::invalid_argument & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "%s", error.what());
      return;
    }
    Cloud out;
    out.header = upper->header;
    out.header.frame_id = "base_link";
    out.height = 1;
    out.is_dense = true;
    sensor_msgs::PointCloud2Modifier format(out);
    format.setPointCloud2FieldsByString(1, "xyz");
    format.resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> xyz(out, "x");
    for (const auto & point : points) {
      xyz[0] = point.x;
      xyz[1] = point.y;
      xyz[2] = point.z;
      ++xyz;
    }
    output_->publish(out);
  }

  using Sync = message_filters::TimeSynchronizer<Cloud, Cloud>;
  message_filters::Subscriber<Cloud> upper_, lower_;
  std::shared_ptr<Sync> pairs_;
  rclcpp::Publisher<Cloud>::SharedPtr output_;
  float upper_height_, lower_height_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CartSnapshot>());
  rclcpp::shutdown();
}
