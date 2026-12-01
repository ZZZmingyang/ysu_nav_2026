#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace
{
using Cloud = livox_ros_driver2::msg::CustomMsg;
using Point = livox_ros_driver2::msg::CustomPoint;
using Diagnostic = diagnostic_msgs::msg::DiagnosticStatus;
using Clock = std::chrono::steady_clock;
using Stamp = int64_t;
using Milliseconds = std::chrono::milliseconds;

constexpr Stamp kNsPerMs = 1'000'000;
constexpr Stamp kNsPerSec = 1'000'000'000;
constexpr Stamp kMaxStamp =
  (static_cast<Stamp>(std::numeric_limits<int32_t>::max()) + 1) * kNsPerSec - 1;

struct TimedPoint
{
  Stamp time;
  Point point;
};

struct Window
{
  Clock::time_point first_received;
  std::vector<TimedPoint> points;
  bool overflow = false;
};

struct Input
{
  Stamp last_start = -1;
  Clock::time_point last_received;
  std::map<Stamp, Window> windows;
  uint64_t frames = 0;
  uint64_t points = 0;
  uint64_t rejected_frames = 0;
  uint64_t late_points = 0;
  uint64_t dropped_windows = 0;
};

#pragma pack(push, 1)
struct PackedPoint
{
  float x, y, z, intensity;
  uint8_t tag, line;
  double timestamp;
};
#pragma pack(pop)
static_assert(sizeof(PackedPoint) == 26);

class FusionNode : public rclcpp::Node
{
public:
  FusionNode() : Node("dual_lidar_fusion"), tf_(get_clock()), listener_(tf_)
  {
    rcl_interfaces::msg::ParameterDescriptor startup;
    startup.read_only = true;
    const auto parameter = [this, &startup](const auto * name, const auto & value) {
      return declare_parameter(name, value, startup);
    };
    mode_ = parameter("mode", std::string("auto"));
    primary_frame_ = parameter("primary_frame", std::string("front_mid360"));
    secondary_frame_ = parameter("secondary_frame", std::string("agras_mid360"));
    const auto window_ms = parameter("window_ms", int64_t{50});
    const auto input_span_ms = parameter("max_input_span_ms", int64_t{150});
    max_wait_ = Milliseconds(parameter("max_wait_ms", int64_t{120}));
    sync_timeout_ = Milliseconds(parameter("sync_timeout_ms", int64_t{1000}));
    secondary_offset_ns_ = parameter("secondary_time_offset_ns", int64_t{0});
    const auto min_overlap_ms = parameter("min_window_overlap_ms", int64_t{0});
    const auto clock_step_ms = parameter("max_clock_step_ms", int64_t{1000});
    const auto buffered = parameter("max_buffered_windows", int64_t{8});
    const auto points = parameter("max_points_per_window", int64_t{100000});
    const auto lidar_id = parameter("fused_lidar_id", int64_t{0});
    const bool publish_preview = parameter("publish_preview", true);
    const bool publish_pointcloud2 = parameter("publish_pointcloud2", false);
    const auto primary_topic = parameter("primary_topic", std::string("livox/lidar"));
    const auto secondary_topic = parameter("secondary_topic", std::string("agras/livox/lidar"));
    const auto output_topic = parameter("output_topic", std::string("livox/lidar_fused"));
    const auto pointcloud2_topic =
      parameter("pointcloud2_topic", std::string("livox/lidar_fused/pointcloud"));
    const auto preview_topic = parameter("preview_topic", std::string("livox/lidar_fused_preview"));
    const auto sync_topic = parameter("sync_status_topic", std::string("lidar_fusion/sync_verified"));

    if ((mode_ != "single" && mode_ != "dual" && mode_ != "auto") ||
      primary_frame_.empty() || secondary_frame_.empty() || primary_frame_ == secondary_frame_ ||
      window_ms < 1 || window_ms > 1000 || input_span_ms < 1 || input_span_ms > 1000 ||
      max_wait_ <= Milliseconds(0) || max_wait_ > Milliseconds(2000) ||
      sync_timeout_ <= Milliseconds(0) || sync_timeout_ > Milliseconds(10000) ||
      min_overlap_ms < 0 || min_overlap_ms >= window_ms ||
      clock_step_ms < 1 || clock_step_ms > 10000 ||
      secondary_offset_ns_ <= -kNsPerSec || secondary_offset_ns_ >= kNsPerSec ||
      buffered < 2 || buffered > 64 || points < 1 || points > 1'000'000 ||
      lidar_id < 0 || lidar_id > 255)
    {
      throw std::invalid_argument("Invalid dual_lidar_fusion parameters");
    }
    window_ns_ = window_ms * kNsPerMs;
    input_span_ns_ = input_span_ms * kNsPerMs;
    min_overlap_ns_ = min_overlap_ms * kNsPerMs;
    max_clock_step_ns_ = clock_step_ms * kNsPerMs;
    max_buffered_windows_ = static_cast<size_t>(buffered);
    max_points_per_window_ = static_cast<size_t>(points);
    fused_lidar_id_ = static_cast<uint8_t>(lidar_id);

    std::set<std::string> resolved_topics;
    const auto add_topic = [this, &resolved_topics](const std::string & name) {
      return resolved_topics.insert(get_node_topics_interface()->resolve_topic_name(name)).second;
    };
    if (!add_topic(primary_topic) || !add_topic(secondary_topic) || !add_topic(output_topic) ||
      (publish_preview && !add_topic(preview_topic)) ||
      (publish_pointcloud2 && !add_topic(pointcloud2_topic)))
    {
      throw std::invalid_argument("Fusion inputs and outputs must use distinct topics");
    }

    const auto input_qos = rclcpp::SensorDataQoS().keep_last(16);
    output_ = create_publisher<Cloud>(output_topic, rclcpp::QoS(16));
    if (publish_pointcloud2) {
      pointcloud2_ =
        create_publisher<sensor_msgs::msg::PointCloud2>(pointcloud2_topic, rclcpp::SensorDataQoS());
    }
    if (publish_preview && mode_ != "single") {
      preview_ = create_publisher<sensor_msgs::msg::PointCloud2>(preview_topic, rclcpp::SensorDataQoS());
    }
    primary_ = create_subscription<Cloud>(
      primary_topic, input_qos, [this](Cloud::ConstSharedPtr msg) {receive(*msg, 0);});
    if (mode_ != "single") {
      secondary_ = create_subscription<Cloud>(
        secondary_topic, input_qos, [this](Cloud::ConstSharedPtr msg) {receive(*msg, 1);});
      sync_ = create_subscription<std_msgs::msg::Bool>(
        sync_topic, rclcpp::QoS(1).best_effort(), [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
          const auto now = Clock::now();
          if (!msg->data) {
            sync_last_.reset();
          } else {
            if (!verified(now)) {
              sync_since_ = now;
            }
            sync_last_ = now;
          }
        });
    }
    diagnostics_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("lidar_fusion/diagnostics", 10);
    drain_timer_ = create_wall_timer(Milliseconds(5), [this]() {drain(Clock::now());});
    diagnostic_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {publishDiagnostics();});
  }

private:
  bool verified(Clock::time_point now) const
  {
    return sync_last_ && now - *sync_last_ <= sync_timeout_;
  }

  bool valid(const Cloud & msg, size_t source) const
  {
    const auto & expected_frame = source == 0 ? primary_frame_ : secondary_frame_;
    const auto & stamp = msg.header.stamp;
    if (msg.header.frame_id != expected_frame || msg.points.empty() ||
      msg.points.size() != msg.point_num || msg.points.size() > max_points_per_window_ ||
      stamp.sec < 0 || stamp.nanosec >= kNsPerSec ||
      msg.timebase != static_cast<uint64_t>(stamp.sec) * kNsPerSec + stamp.nanosec ||
      msg.timebase > static_cast<uint64_t>(kMaxStamp - input_span_ns_))
    {
      return false;
    }
    return std::all_of(msg.points.begin(), msg.points.end(), [this](const Point & p) {
      return p.offset_time <= input_span_ns_ &&
             std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
    });
  }

  void receive(const Cloud & msg, size_t source)
  {
    const auto now = Clock::now();
    auto & input = inputs_[source];
    ++input.frames;
    input.points += msg.points.size();
    if (!valid(msg, source)) {
      ++input.rejected_frames;
      return;
    }
    const Stamp start = static_cast<Stamp>(msg.timebase) + (source == 0 ? 0 : secondary_offset_ns_);
    const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(
      now - input.last_received).count();
    const bool clock_jump = input.last_start >= 0 &&
      (start < input.last_start - input_span_ns_ ||
      (!get_clock()->ros_time_is_active() && start - input.last_start - elapsed > max_clock_step_ns_));
    if (clock_jump) {
      sync_last_.reset();
      ++clock_resets_;
    }
    if (clock_jump || start < 0 || start > kMaxStamp - input_span_ns_ || start <= input.last_start) {
      ++input.rejected_frames;
      return;
    }
    tf2::Transform transform;
    if (source != 0) {
      try {
        const auto tf = tf_.lookupTransform(primary_frame_, secondary_frame_, tf2::TimePointZero);
        const auto & q = tf.transform.rotation;
        const auto & t = tf.transform.translation;
        transform = tf2::Transform(tf2::Quaternion(q.x, q.y, q.z, q.w), tf2::Vector3(t.x, t.y, t.z));
      } catch (const tf2::TransformException &) {
        ++tf_failures_;
        ++input.rejected_frames;
        return;
      }
    }

    input.last_start = start;
    input.last_received = now;
    for (auto point : msg.points) {
      const Stamp time = start + point.offset_time;
      const Stamp key = time - time % window_ns_;
      if (last_closed_ && key <= *last_closed_) {
        ++input.late_points;
        continue;
      }
      auto [it, inserted] = input.windows.try_emplace(key);
      auto & bucket = it->second;
      if (inserted) {
        bucket.first_received = now;
      }
      if (bucket.points.size() >= max_points_per_window_) {
        bucket.overflow = true;
        ++overflow_points_;
        continue;
      }
      if (source != 0) {
        const auto p = transform * tf2::Vector3(point.x, point.y, point.z);
        point.x = p.x();
        point.y = p.y();
        point.z = p.z();
      }
      bucket.points.push_back({time, point});
    }
    drain(now);
    while (input.windows.size() > max_buffered_windows_) {
      ++input.dropped_windows;
      input.windows.erase(input.windows.begin());
    }
  }

  void drain(Clock::time_point now)
  {
    auto & primary = inputs_[0];
    auto & secondary = inputs_[1];
    while (!primary.windows.empty()) {
      auto front = primary.windows.begin();
      const Stamp key = front->first;
      const Stamp end = key + window_ns_;
      const auto received = front->second.first_received;
      const bool expired = now - received >= max_wait_;
      const bool primary_ready = primary.last_start >= end;
      if (!primary_ready && !expired) {
        return;
      }
      const bool gate = verified(now);
      const bool need_secondary = gate || (mode_ == "dual" && preview_);
      const bool secondary_ready = secondary.last_start >= end;
      if (need_secondary && !secondary_ready && !expired) {
        return;
      }

      const auto back = secondary.windows.find(key);
      const bool has_secondary = back != secondary.windows.end();
      const bool matched = primary_ready && secondary_ready && has_secondary &&
        !front->second.overflow && !back->second.overflow &&
        overlap(front->second.points, back->second.points);
      const bool verified_pair = matched && gate &&
        received >= sync_since_ && back->second.first_received >= sync_since_;
      Cloud::UniquePtr fused;
      if (verified_pair || (preview_ && matched)) {
        fused = build(front->second.points, &back->second.points);
      }
      if (preview_ && fused) {
        preview_->publish(buildPointCloud2(*fused));
        ++preview_windows_;
      }
      if (mode_ != "single" && !matched) {
        ++unmatched_windows_;
      }
      if (verified_pair || (mode_ != "dual" && !front->second.overflow)) {
        auto output = verified_pair ? std::move(fused) : build(front->second.points, nullptr);
        last_output_points_ = output->point_num;
        if (pointcloud2_) {
          pointcloud2_->publish(buildPointCloud2(*output));
        }
        output_->publish(std::move(output));
        active_ = verified_pair ? "dual" : "single";
        verified_pair ? ++dual_windows_ : ++single_windows_;
      } else {
        active_ = "waiting";
        ++dropped_windows_;
      }
      last_wait_ms_ = std::chrono::duration<double, std::milli>(now - received).count();
      last_closed_ = key;
      primary.windows.erase(front);
      secondary.windows.erase(secondary.windows.begin(), secondary.windows.upper_bound(key));
    }
  }

  bool overlap(const std::vector<TimedPoint> & front, const std::vector<TimedPoint> & back)
  {
    const auto earlier = [](const auto & a, const auto & b) {return a.time < b.time;};
    const auto a = std::minmax_element(front.begin(), front.end(), earlier);
    const auto b = std::minmax_element(back.begin(), back.end(), earlier);
    last_start_delta_ms_ = static_cast<double>(b.first->time - a.first->time) / kNsPerMs;
    const auto shared = std::min(a.second->time, b.second->time) -
      std::max(a.first->time, b.first->time);
    return shared >= min_overlap_ns_;
  }

  Cloud::UniquePtr build(
    const std::vector<TimedPoint> & front, const std::vector<TimedPoint> * back)
  {
    const auto start = Clock::now();
    auto output = std::make_unique<Cloud>();
    std::vector<const TimedPoint *> points;
    points.reserve(front.size() + (back ? back->size() : 0));
    for (const auto & p : front) {
      points.push_back(&p);
    }
    if (back) {
      for (const auto & p : *back) {
        points.push_back(&p);
      }
    }
    std::stable_sort(points.begin(), points.end(), [](const auto * a, const auto * b) {
      return a->time < b->time;
    });
    const Stamp base = points.front()->time;
    output->header.frame_id = primary_frame_;
    output->header.stamp = rclcpp::Time(base);
    output->timebase = base;
    output->lidar_id = fused_lidar_id_;
    output->point_num = static_cast<uint32_t>(points.size());
    output->points.reserve(points.size());
    for (const auto * p : points) {
      auto point = p->point;
      // The validated window width is at most one second, below UINT32_MAX ns.
      point.offset_time = static_cast<uint32_t>(p->time - base);
      output->points.push_back(point);
    }
    last_build_ms_ = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    return output;
  }

  sensor_msgs::msg::PointCloud2 buildPointCloud2(const Cloud & cloud) const
  {
    using Field = sensor_msgs::msg::PointField;
    sensor_msgs::msg::PointCloud2 out;
    out.header = cloud.header;
    out.height = 1;
    out.width = cloud.point_num;
    out.is_dense = true;
    out.point_step = sizeof(PackedPoint);
    out.row_step = out.width * out.point_step;
    const auto field = [&out](const char * name, uint32_t offset, uint8_t type) {
      auto & f = out.fields.emplace_back();
      f.name = name;
      f.offset = offset;
      f.datatype = type;
      f.count = 1;
    };
    field("x", 0, Field::FLOAT32);
    field("y", 4, Field::FLOAT32);
    field("z", 8, Field::FLOAT32);
    field("intensity", 12, Field::FLOAT32);
    field("tag", 16, Field::UINT8);
    field("line", 17, Field::UINT8);
    field("timestamp", 18, Field::FLOAT64);
    out.data.resize(out.row_step);
    size_t index = 0;
    for (const auto & p : cloud.points) {
      const PackedPoint packed{p.x, p.y, p.z, static_cast<float>(p.reflectivity), p.tag, p.line,
        static_cast<double>(cloud.timebase + p.offset_time)};
      std::memcpy(out.data.data() + index * out.point_step, &packed, sizeof(packed));
      ++index;
    }
    return out;
  }

  void publishDiagnostics()
  {
    diagnostic_msgs::msg::DiagnosticArray msg;
    msg.header.stamp = get_clock()->now();
    auto & status = msg.status.emplace_back();
    status.name = get_fully_qualified_name();
    status.hardware_id = primary_frame_ + "+" + secondary_frame_;
    const bool gate = verified(Clock::now());
    status.level = mode_ == "single" ? Diagnostic::OK : Diagnostic::WARN;
    status.message = mode_ == "single" ? "Primary only" :
      (gate ? "Waiting for a valid dual window" : "No verified common time source");
    if (mode_ != "single" && gate && active_ == "dual") {
      status.level = Diagnostic::OK;
      status.message = "Dual input active";
    }
    const auto add = [&status](const std::string & name, const std::string & value) {
      auto & kv = status.values.emplace_back();
      kv.key = name;
      kv.value = value;
    };
    add("mode", mode_);
    add("active_output", active_);
    add("time_sync_verified", gate ? "true" : "false");
    for (size_t i = 0; i < inputs_.size(); ++i) {
      const auto prefix = i == 0 ? std::string("primary.") : std::string("secondary.");
      const auto & input = inputs_[i];
      add(prefix + "frames", std::to_string(input.frames));
      add(prefix + "points", std::to_string(input.points));
      add(prefix + "rejected_frames", std::to_string(input.rejected_frames));
      add(prefix + "late_points", std::to_string(input.late_points));
      add(prefix + "buffer_dropped_windows", std::to_string(input.dropped_windows));
    }
    add("last_window_start_delta_ms", std::to_string(last_start_delta_ms_));
    add("last_build_ms", std::to_string(last_build_ms_));
    add("last_queue_wait_ms", std::to_string(last_wait_ms_));
    add("last_output_points", std::to_string(last_output_points_));
    add("single_windows", std::to_string(single_windows_));
    add("dual_windows", std::to_string(dual_windows_));
    add("preview_windows", std::to_string(preview_windows_));
    add("dropped_windows", std::to_string(dropped_windows_));
    add("unmatched_windows", std::to_string(unmatched_windows_));
    add("tf_failures", std::to_string(tf_failures_));
    add("clock_resets", std::to_string(clock_resets_));
    add("overflow_points", std::to_string(overflow_points_));
    diagnostics_->publish(msg);
  }

  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_;
  std::array<Input, 2> inputs_;
  std::string mode_, primary_frame_, secondary_frame_, active_ = "waiting";
  Stamp window_ns_, input_span_ns_, secondary_offset_ns_, min_overlap_ns_, max_clock_step_ns_;
  size_t max_buffered_windows_, max_points_per_window_;
  uint8_t fused_lidar_id_;
  Milliseconds max_wait_, sync_timeout_;
  std::optional<Stamp> last_closed_;
  std::optional<Clock::time_point> sync_last_;
  Clock::time_point sync_since_;
  uint64_t tf_failures_ = 0, clock_resets_ = 0, overflow_points_ = 0;
  uint64_t dual_windows_ = 0, single_windows_ = 0, preview_windows_ = 0;
  uint64_t dropped_windows_ = 0, unmatched_windows_ = 0, last_output_points_ = 0;
  double last_start_delta_ms_ = 0, last_wait_ms_ = 0, last_build_ms_ = 0;
  rclcpp::Subscription<Cloud>::SharedPtr primary_, secondary_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sync_;
  rclcpp::Publisher<Cloud>::SharedPtr output_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud2_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr preview_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::TimerBase::SharedPtr drain_timer_, diagnostic_timer_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FusionNode>());
  rclcpp::shutdown();
}
