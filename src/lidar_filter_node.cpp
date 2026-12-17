// ROS 2 wrapper around lidar_filter::apply(): parameters, QoS, message conversion, timing.
#include <algorithm>
#include <chrono>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <variant>
#include <vector>

#include <pcl_conversions/pcl_conversions.h>

#include "lidar_filter_node/filter_pipeline.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace
{
using lidar_filter::FilterParams;

// One table drives declaration, runtime updates and validation of every filter parameter.
using Field = std::variant<bool FilterParams::*, int FilterParams::*, double FilterParams::*>;
struct ParamSpec
{
  const char * name;
  Field field;
};

const std::vector<ParamSpec> kParams = {
  {"enable_tilt_compensation", &FilterParams::enable_tilt_compensation},
  {"restore_sensor_frame", &FilterParams::restore_sensor_frame},
  {"lidar_roll_deg", &FilterParams::lidar_roll_deg},
  {"lidar_pitch_deg", &FilterParams::lidar_pitch_deg},
  {"enable_height_filter", &FilterParams::enable_height_filter},
  {"lidar_height", &FilterParams::lidar_height},
  {"ground_clearance", &FilterParams::ground_clearance},
  {"max_height", &FilterParams::max_height},
  {"enable_range_filter", &FilterParams::enable_range_filter},
  {"min_range", &FilterParams::min_range},
  {"max_range", &FilterParams::max_range},
  {"enable_ego_box_filter", &FilterParams::enable_ego_box_filter},
  {"ego_min_x", &FilterParams::ego_min_x},
  {"ego_max_x", &FilterParams::ego_max_x},
  {"ego_min_y", &FilterParams::ego_min_y},
  {"ego_max_y", &FilterParams::ego_max_y},
  {"ego_min_z", &FilterParams::ego_min_z},
  {"ego_max_z", &FilterParams::ego_max_z},
  {"enable_voxel_filter", &FilterParams::enable_voxel_filter},
  {"voxel_leaf_size", &FilterParams::voxel_leaf_size},
  {"enable_sor_filter", &FilterParams::enable_sor_filter},
  {"sor_mean_k", &FilterParams::sor_mean_k},
  {"sor_stddev_mul_thresh", &FilterParams::sor_stddev_mul_thresh},
};

const std::vector<std::string> kStartupOnly = {"input_topic", "output_topic", "use_sensor_data_qos"};
}  // namespace

class LidarFilterNode : public rclcpp::Node
{
public:
  explicit LidarFilterNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("lidar_filter_node", options)
  {
    const auto input_topic = declare_parameter<std::string>("input_topic", "/velodyne_points");
    const auto output_topic =
      declare_parameter<std::string>("output_topic", "/velodyne_points_filtered");
    const bool sensor_qos = declare_parameter<bool>("use_sensor_data_qos", true);

    for (const auto & spec : kParams) {
      std::visit(
        [&](auto member) {
          using T = std::decay_t<decltype(params_.*member)>;
          if constexpr (std::is_same_v<T, int>) {
            params_.*member = static_cast<int>(declare_parameter<int64_t>(spec.name, params_.*member));
          } else {
            params_.*member = declare_parameter<T>(spec.name, params_.*member);
          }
        },
        spec.field);
    }
    // Refuse to start with an inconsistent configuration instead of filtering with it.
    if (const auto error = lidar_filter::validate(params_)) {
      throw std::invalid_argument("Invalid lidar_filter_node parameters: " + *error);
    }

    param_callback_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & changed) { return on_set(changed); });

    const rclcpp::QoS qos = sensor_qos ? rclcpp::SensorDataQoS() : rclcpp::QoS(10);
    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic, qos);
    subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic, qos,
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { on_cloud(*msg); });

    RCLCPP_INFO(
      get_logger(), "Filtering '%s' -> '%s' (QoS: %s)", input_topic.c_str(), output_topic.c_str(),
      sensor_qos ? "sensor data" : "reliable, depth 10");
  }

private:
  rcl_interfaces::msg::SetParametersResult on_set(const std::vector<rclcpp::Parameter> & changed)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    std::lock_guard<std::mutex> lock(mutex_);
    FilterParams candidate = params_;
    for (const auto & param : changed) {
      const auto & name = param.get_name();
      if (std::find(kStartupOnly.begin(), kStartupOnly.end(), name) != kStartupOnly.end()) {
        result.successful = false;
        result.reason = name + " can only be set at startup";
        return result;
      }
      for (const auto & spec : kParams) {
        if (name != spec.name) {
          continue;
        }
        std::visit(
          [&](auto member) {
            using T = std::decay_t<decltype(candidate.*member)>;
            if constexpr (std::is_same_v<T, bool>) {
              candidate.*member = param.as_bool();
            } else if constexpr (std::is_same_v<T, int>) {
              candidate.*member = static_cast<int>(param.as_int());
            } else {
              candidate.*member = param.as_double();
            }
          },
          spec.field);
      }
    }
    if (const auto error = lidar_filter::validate(candidate)) {
      result.successful = false;
      result.reason = *error;
      return result;
    }
    params_ = candidate;
    return result;
  }

  void on_cloud(const sensor_msgs::msg::PointCloud2 & msg)
  {
    const auto start = std::chrono::steady_clock::now();
    FilterParams params;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      params = params_;
    }

    lidar_filter::Cloud input;
    pcl::fromROSMsg(msg, input);
    const auto output = lidar_filter::apply(input, params);

    sensor_msgs::msg::PointCloud2 out;
    pcl::toROSMsg(*output, out);
    out.header = msg.header;
    publisher_->publish(out);

    const double ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 2000, "points %zu -> %zu in %.2f ms", input.size(),
      output->size(), ms);
  }

  std::mutex mutex_;
  FilterParams params_;
  OnSetParametersCallbackHandle::SharedPtr param_callback_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<LidarFilterNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("lidar_filter_node"), "%s", e.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
