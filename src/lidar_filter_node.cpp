#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/header.hpp"
#include "tf2_ros/static_transform_broadcaster.h"

#include <pcl/common/transforms.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

namespace
{
constexpr double kDegToRad = M_PI / 180.0;

struct FilterParams
{
  // LiDAR montaj ve eğim telafisi
  bool enable_tilt_compensation{false};
  bool restore_sensor_frame{true};
  double lidar_roll_deg{0.0};
  double lidar_pitch_deg{0.0};

  // Yükseklik / Zemin-Tavan filtresi
  bool enable_height_filter{true};
  double lidar_height{0.80};
  double ground_clearance{0.15};
  double max_height{2.20};

  // Radyal menzil filtresi
  bool enable_range_filter{true};
  double min_range{0.40};
  double max_range{30.0};

  // Robot gövdesi (Ego-vehicle) kesme kutusu
  bool enable_ego_box_filter{false};
  double ego_min_x{-0.50};
  double ego_max_x{0.50};
  double ego_min_y{-0.40};
  double ego_max_y{0.40};
  double ego_min_z{-0.80};
  double ego_max_z{0.30};

  // Voxel Grid seyreltme
  bool enable_voxel_filter{true};
  double voxel_leaf_size{0.05};

  // Statistical Outlier Removal (gürültü filtresi)
  bool enable_sor_filter{true};
  int sor_mean_k{50};
  double sor_stddev_mul_thresh{1.0};
};

}  // namespace

class LidarFilterNode : public rclcpp::Node
{
public:
  LidarFilterNode() : Node("lidar_filter_node")
  {
    declare_and_load_parameters();
    tf_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(this);

    // Runtime parametre değişikliklerini doğrulayarak kabul eden callback
    param_callback_handle_ = this->add_on_set_parameters_callback(
      std::bind(&LidarFilterNode::on_parameters_set, this, std::placeholders::_1));

    const std::string input_topic = this->get_parameter("input_topic").as_string();
    const std::string output_topic = this->get_parameter("output_topic").as_string();
    const bool use_sensor_qos = this->get_parameter("use_sensor_data_qos").as_bool();

    const rclcpp::QoS qos = use_sensor_qos ? rclcpp::SensorDataQoS() : rclcpp::QoS(10);

    subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic, qos,
      std::bind(&LidarFilterNode::cloud_callback, this, std::placeholders::_1));

    publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(output_topic, qos);

    RCLCPP_INFO(
      this->get_logger(),
      "LidarFilterNode başlatıldı | Giriş: '%s' -> Çıkış: '%s' | QoS: %s",
      input_topic.c_str(), output_topic.c_str(),
      use_sensor_qos ? "SensorDataQoS" : "Default(10)");
  }

private:
  void declare_and_load_parameters()
  {
    // Topic & QoS (başlangıç parametreleri)
    this->declare_parameter<std::string>("input_topic", "/velodyne_points");
    this->declare_parameter<std::string>("output_topic", "/velodyne_points_filtered");
    this->declare_parameter<bool>("use_sensor_data_qos", true);
    leveled_frame_id_ =
      this->declare_parameter<std::string>("leveled_frame_id", "lidar_leveled");
    if (leveled_frame_id_.empty()) {
      throw std::invalid_argument("leveled_frame_id boş olamaz.");
    }

    // Eğim telafisi
    params_.enable_tilt_compensation =
      this->declare_parameter<bool>("enable_tilt_compensation", params_.enable_tilt_compensation);
    params_.restore_sensor_frame =
      this->declare_parameter<bool>("restore_sensor_frame", params_.restore_sensor_frame);
    params_.lidar_roll_deg =
      this->declare_parameter<double>("lidar_roll_deg", params_.lidar_roll_deg);
    params_.lidar_pitch_deg =
      this->declare_parameter<double>("lidar_pitch_deg", params_.lidar_pitch_deg);

    // Yükseklik / zemin-tavan filtresi
    params_.enable_height_filter =
      this->declare_parameter<bool>("enable_height_filter", params_.enable_height_filter);
    params_.lidar_height =
      this->declare_parameter<double>("lidar_height", params_.lidar_height);
    params_.ground_clearance =
      this->declare_parameter<double>("ground_clearance", params_.ground_clearance);
    params_.max_height =
      this->declare_parameter<double>("max_height", params_.max_height);

    // Menzil filtresi
    params_.enable_range_filter =
      this->declare_parameter<bool>("enable_range_filter", params_.enable_range_filter);
    params_.min_range =
      this->declare_parameter<double>("min_range", params_.min_range);
    params_.max_range =
      this->declare_parameter<double>("max_range", params_.max_range);

    // Robot gövdesi (ego-box) filtresi
    params_.enable_ego_box_filter =
      this->declare_parameter<bool>("enable_ego_box_filter", params_.enable_ego_box_filter);
    params_.ego_min_x = this->declare_parameter<double>("ego_min_x", params_.ego_min_x);
    params_.ego_max_x = this->declare_parameter<double>("ego_max_x", params_.ego_max_x);
    params_.ego_min_y = this->declare_parameter<double>("ego_min_y", params_.ego_min_y);
    params_.ego_max_y = this->declare_parameter<double>("ego_max_y", params_.ego_max_y);
    params_.ego_min_z = this->declare_parameter<double>("ego_min_z", params_.ego_min_z);
    params_.ego_max_z = this->declare_parameter<double>("ego_max_z", params_.ego_max_z);

    // Voxel Grid
    params_.enable_voxel_filter =
      this->declare_parameter<bool>("enable_voxel_filter", params_.enable_voxel_filter);
    params_.voxel_leaf_size =
      this->declare_parameter<double>("voxel_leaf_size", params_.voxel_leaf_size);

    // Statistical Outlier Removal
    params_.enable_sor_filter =
      this->declare_parameter<bool>("enable_sor_filter", params_.enable_sor_filter);
    params_.sor_mean_k =
      this->declare_parameter<int>("sor_mean_k", params_.sor_mean_k);
    params_.sor_stddev_mul_thresh =
      this->declare_parameter<double>("sor_stddev_mul_thresh", params_.sor_stddev_mul_thresh);

    std::string error_reason;
    if (!validate_params(params_, error_reason)) {
      // Geçersiz değerlerle çalışmak yerine açık bir hatayla dur
      throw std::invalid_argument("Geçersiz başlangıç parametresi: " + error_reason);
    }
  }

  static bool validate_params(const FilterParams & p, std::string & reason)
  {
    if (p.lidar_height < 0.0) {
      reason = "lidar_height negatif olamaz.";
      return false;
    }
    if (p.max_height <= p.ground_clearance) {
      reason = "max_height, ground_clearance değerinden büyük olmalıdır.";
      return false;
    }
    if (p.min_range < 0.0 || p.max_range <= p.min_range) {
      reason = "0 <= min_range < max_range koşulu sağlanmalıdır.";
      return false;
    }
    if (p.ego_min_x >= p.ego_max_x || p.ego_min_y >= p.ego_max_y || p.ego_min_z >= p.ego_max_z) {
      reason = "ego_min_* değerleri karşılık gelen ego_max_* değerlerinden küçük olmalıdır.";
      return false;
    }
    if (p.voxel_leaf_size <= 0.0) {
      reason = "voxel_leaf_size 0'dan büyük olmalıdır.";
      return false;
    }
    if (p.sor_mean_k < 1) {
      reason = "sor_mean_k en az 1 olmalıdır.";
      return false;
    }
    if (p.sor_stddev_mul_thresh <= 0.0) {
      reason = "sor_stddev_mul_thresh 0'dan büyük olmalıdır.";
      return false;
    }
    return true;
  }

  rcl_interfaces::msg::SetParametersResult on_parameters_set(
    const std::vector<rclcpp::Parameter> & parameters)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    std::lock_guard<std::mutex> lock(params_mutex_);
    FilterParams candidate = params_;

    for (const auto & param : parameters) {
      const auto & name = param.get_name();
      if (name == "enable_tilt_compensation") {
        candidate.enable_tilt_compensation = param.as_bool();
      } else if (name == "restore_sensor_frame") {
        candidate.restore_sensor_frame = param.as_bool();
      } else if (name == "lidar_roll_deg") {
        candidate.lidar_roll_deg = param.as_double();
      } else if (name == "lidar_pitch_deg") {
        candidate.lidar_pitch_deg = param.as_double();
      } else if (name == "enable_height_filter") {
        candidate.enable_height_filter = param.as_bool();
      } else if (name == "lidar_height") {
        candidate.lidar_height = param.as_double();
      } else if (name == "ground_clearance") {
        candidate.ground_clearance = param.as_double();
      } else if (name == "max_height") {
        candidate.max_height = param.as_double();
      } else if (name == "enable_range_filter") {
        candidate.enable_range_filter = param.as_bool();
      } else if (name == "min_range") {
        candidate.min_range = param.as_double();
      } else if (name == "max_range") {
        candidate.max_range = param.as_double();
      } else if (name == "enable_ego_box_filter") {
        candidate.enable_ego_box_filter = param.as_bool();
      } else if (name == "ego_min_x") {
        candidate.ego_min_x = param.as_double();
      } else if (name == "ego_max_x") {
        candidate.ego_max_x = param.as_double();
      } else if (name == "ego_min_y") {
        candidate.ego_min_y = param.as_double();
      } else if (name == "ego_max_y") {
        candidate.ego_max_y = param.as_double();
      } else if (name == "ego_min_z") {
        candidate.ego_min_z = param.as_double();
      } else if (name == "ego_max_z") {
        candidate.ego_max_z = param.as_double();
      } else if (name == "enable_voxel_filter") {
        candidate.enable_voxel_filter = param.as_bool();
      } else if (name == "voxel_leaf_size") {
        candidate.voxel_leaf_size = param.as_double();
      } else if (name == "enable_sor_filter") {
        candidate.enable_sor_filter = param.as_bool();
      } else if (name == "sor_mean_k") {
        candidate.sor_mean_k = static_cast<int>(param.as_int());
      } else if (name == "sor_stddev_mul_thresh") {
        candidate.sor_stddev_mul_thresh = param.as_double();
      } else if (name == "input_topic" || name == "output_topic" ||
        name == "use_sensor_data_qos" || name == "leveled_frame_id")
      {
        result.successful = false;
        result.reason = name + " yalnızca düğüm başlatılırken ayarlanabilir.";
        return result;
      }
    }

    std::string reason;
    if (!validate_params(candidate, reason)) {
      result.successful = false;
      result.reason = reason;
      return result;
    }

    params_ = candidate;
    return result;
  }

  static pcl::PointCloud<pcl::PointXYZ>::Ptr apply_range_filter(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr & input,
    double min_range,
    double max_range)
  {
    auto output = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    output->points.reserve(input->points.size());

    const float min_sq = static_cast<float>(min_range * min_range);
    const float max_sq = static_cast<float>(max_range * max_range);

    for (const auto & pt : input->points) {
      const float dist_sq = pt.x * pt.x + pt.y * pt.y + pt.z * pt.z;
      if (dist_sq >= min_sq && dist_sq <= max_sq) {
        output->points.push_back(pt);
      }
    }
    output->width = static_cast<uint32_t>(output->points.size());
    output->height = 1;
    output->is_dense = true;
    return output;
  }

  void cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    const auto t_start = std::chrono::steady_clock::now();

    FilterParams p;
    {
      std::lock_guard<std::mutex> lock(params_mutex_);
      p = params_;
    }

    // 1. ROS 2 mesajını PCL formatına çevir ve geçersiz (NaN/Inf) noktaları temizle
    auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    pcl::fromROSMsg(*msg, *cloud);
    const std::size_t raw_size = cloud->size();

    std::vector<int> valid_indices;
    pcl::removeNaNFromPointCloud(*cloud, *cloud, valid_indices);

    if (cloud->empty()) {
      publish_cloud(cloud, msg->header);
      return;
    }

    // 2. Robot gövdesi (Ego-Vehicle) kesme kutusu (sensör ekseninde)
    if (p.enable_ego_box_filter && !cloud->empty()) {
      auto filtered = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
      pcl::CropBox<pcl::PointXYZ> crop_box;
      crop_box.setInputCloud(cloud);
      crop_box.setMin(Eigen::Vector4f(
        static_cast<float>(p.ego_min_x),
        static_cast<float>(p.ego_min_y),
        static_cast<float>(p.ego_min_z), 1.0f));
      crop_box.setMax(Eigen::Vector4f(
        static_cast<float>(p.ego_max_x),
        static_cast<float>(p.ego_max_y),
        static_cast<float>(p.ego_max_z), 1.0f));
      crop_box.setNegative(true);  // Kutu içindeki robot noktalarını sil
      crop_box.filter(*filtered);
      cloud = filtered;
    }

    // 3. Radyal menzil filtresi (min_range .. max_range)
    if (p.enable_range_filter && !cloud->empty()) {
      cloud = apply_range_filter(cloud, p.min_range, p.max_range);
    }

    // 4. Eğim telafisi (roll / pitch -> yatay düzleme hizalama)
    Eigen::Affine3f level_transform = Eigen::Affine3f::Identity();
    const bool apply_tilt = p.enable_tilt_compensation &&
      (std::abs(p.lidar_roll_deg) > 1e-6 || std::abs(p.lidar_pitch_deg) > 1e-6);

    if (apply_tilt && !cloud->empty()) {
      const float roll = static_cast<float>(p.lidar_roll_deg * kDegToRad);
      const float pitch = static_cast<float>(p.lidar_pitch_deg * kDegToRad);
      level_transform.rotate(
        Eigen::AngleAxisf(pitch, Eigen::Vector3f::UnitY()) *
        Eigen::AngleAxisf(roll, Eigen::Vector3f::UnitX()));

      auto leveled = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
      pcl::transformPointCloud(*cloud, *leveled, level_transform);
      cloud = leveled;
    }

    // 5. Yükseklik / Zemin & Tavan filtresi (lidar_height bazlı Z PassThrough)
    if (p.enable_height_filter && !cloud->empty()) {
      const float z_min = static_cast<float>(-p.lidar_height + p.ground_clearance);
      const float z_max = static_cast<float>(p.max_height - p.lidar_height);

      auto z_filtered = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
      pcl::PassThrough<pcl::PointXYZ> pass;
      pass.setInputCloud(cloud);
      pass.setFilterFieldName("z");
      pass.setFilterLimits(z_min, z_max);
      pass.filter(*z_filtered);
      cloud = z_filtered;
    }

    // 6. Voxel Grid seyreltme
    if (p.enable_voxel_filter && !cloud->empty()) {
      auto voxel_filtered = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
      pcl::VoxelGrid<pcl::PointXYZ> voxel_filter;
      voxel_filter.setInputCloud(cloud);
      const float leaf = static_cast<float>(p.voxel_leaf_size);
      voxel_filter.setLeafSize(leaf, leaf, leaf);
      voxel_filter.filter(*voxel_filtered);
      cloud = voxel_filtered;
    }

    // 7. Statistical Outlier Removal (gürültü temizleme)
    if (p.enable_sor_filter && !cloud->empty()) {
      auto sor_filtered = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
      pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor_filter;
      sor_filter.setInputCloud(cloud);
      sor_filter.setMeanK(p.sor_mean_k);
      sor_filter.setStddevMulThresh(p.sor_stddev_mul_thresh);
      sor_filter.filter(*sor_filtered);
      cloud = sor_filtered;
    }

    // 8. İsteğe bağlı olarak sensör eksenine geri döndür (TF uyumu için)
    if (apply_tilt && p.restore_sensor_frame && !cloud->empty()) {
      auto restored = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
      pcl::transformPointCloud(*cloud, *restored, level_transform.inverse());
      cloud = restored;
    }

    // Geri döndürülmeyen bulut sensör ekseninde değildir: kendi frame'i ve TF'i ile yayınla
    std_msgs::msg::Header out_header = msg->header;
    if (apply_tilt && !p.restore_sensor_frame) {
      out_header.frame_id = leveled_frame_id_;
      broadcast_leveled_frame(msg->header, level_transform);
    }
    publish_cloud(cloud, out_header);

    const auto t_end = std::chrono::steady_clock::now();
    const double elapsed_ms =
      std::chrono::duration<double, std::milli>(t_end - t_start).count();

    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "Nokta: %zu -> %zu | Süre: %.2f ms",
      raw_size, cloud->size(), elapsed_ms);
  }

  void publish_cloud(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr & cloud,
    const std_msgs::msg::Header & header)
  {
    sensor_msgs::msg::PointCloud2 output_msg;
    pcl::toROSMsg(*cloud, output_msg);
    output_msg.header = header;
    publisher_->publish(output_msg);
  }

  void broadcast_leveled_frame(
    const std_msgs::msg::Header & header, const Eigen::Affine3f & level_transform)
  {
    const Eigen::Quaternionf q(level_transform.rotation().transpose());
    if (header.frame_id == last_parent_frame_ && q.isApprox(last_level_rotation_)) {
      return;  // Statik TF yalnızca değiştiğinde yayınlanır
    }
    geometry_msgs::msg::TransformStamped tf;
    tf.header = header;
    tf.child_frame_id = leveled_frame_id_;
    tf.transform.rotation.x = q.x();
    tf.transform.rotation.y = q.y();
    tf.transform.rotation.z = q.z();
    tf.transform.rotation.w = q.w();
    tf_broadcaster_->sendTransform(tf);
    last_parent_frame_ = header.frame_id;
    last_level_rotation_ = q;
  }

  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> tf_broadcaster_;
  std::string leveled_frame_id_;
  std::string last_parent_frame_;
  Eigen::Quaternionf last_level_rotation_{Eigen::Quaternionf::Identity()};

  std::mutex params_mutex_;
  FilterParams params_;
  OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    rclcpp::spin(std::make_shared<LidarFilterNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("lidar_filter_node"), "%s", e.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
