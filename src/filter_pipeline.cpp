#include "lidar_filter_node/filter_pipeline.hpp"

#include <cmath>
#include <memory>
#include <cstdint>

#include <Eigen/Geometry>
#include <pcl/common/transforms.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>

namespace lidar_filter
{
namespace
{
constexpr double kDegToRad = M_PI / 180.0;

Cloud::Ptr range_filter(const Cloud & input, double min_range, double max_range)
{
  auto output = std::make_shared<Cloud>();
  output->points.reserve(input.points.size());
  const double min_sq = min_range * min_range;
  const double max_sq = max_range * max_range;
  for (const auto & pt : input.points) {
    const double dist_sq = static_cast<double>(pt.x) * pt.x +
      static_cast<double>(pt.y) * pt.y + static_cast<double>(pt.z) * pt.z;
    if (dist_sq >= min_sq && dist_sq <= max_sq) {
      output->points.push_back(pt);
    }
  }
  output->width = static_cast<std::uint32_t>(output->points.size());
  output->height = 1;
  output->is_dense = true;
  return output;
}
}  // namespace

std::optional<std::string> validate(const FilterParams & p)
{
  if (p.lidar_height < 0.0) {
    return "lidar_height must not be negative";
  }
  if (p.max_height <= p.ground_clearance) {
    return "max_height must be greater than ground_clearance";
  }
  if (p.min_range < 0.0 || p.max_range <= p.min_range) {
    return "0 <= min_range < max_range must hold";
  }
  if (p.ego_min_x >= p.ego_max_x || p.ego_min_y >= p.ego_max_y || p.ego_min_z >= p.ego_max_z) {
    return "each ego_min_* must be smaller than the matching ego_max_*";
  }
  if (!(p.voxel_leaf_size > 0.0)) {
    return "voxel_leaf_size must be positive";
  }
  if (p.sor_mean_k < 1) {
    return "sor_mean_k must be at least 1";
  }
  if (!(p.sor_stddev_mul_thresh > 0.0)) {
    return "sor_stddev_mul_thresh must be positive";
  }
  if (std::abs(p.lidar_roll_deg) >= 90.0 || std::abs(p.lidar_pitch_deg) >= 90.0) {
    return "lidar_roll_deg and lidar_pitch_deg must be within (-90, 90)";
  }
  return std::nullopt;
}

Cloud::Ptr apply(const Cloud & input, const FilterParams & p)
{
  // Drop NaN/Inf points ourselves: pcl::removeNaNFromPointCloud() skips the check entirely
  // when the cloud claims is_dense == true, which some drivers report even with NaNs inside.
  auto cloud = std::make_shared<Cloud>();
  cloud->points.reserve(input.points.size());
  for (const auto & pt : input.points) {
    if (std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z)) {
      cloud->points.push_back(pt);
    }
  }
  cloud->width = static_cast<std::uint32_t>(cloud->points.size());
  cloud->height = 1;
  cloud->is_dense = true;
  cloud->header = input.header;

  if (p.enable_ego_box_filter && !cloud->empty()) {
    auto out = std::make_shared<Cloud>();
    pcl::CropBox<pcl::PointXYZ> box;
    box.setInputCloud(cloud);
    box.setMin(Eigen::Vector4f(
      static_cast<float>(p.ego_min_x), static_cast<float>(p.ego_min_y),
      static_cast<float>(p.ego_min_z), 1.0f));
    box.setMax(Eigen::Vector4f(
      static_cast<float>(p.ego_max_x), static_cast<float>(p.ego_max_y),
      static_cast<float>(p.ego_max_z), 1.0f));
    box.setNegative(true);  // drop the points inside the robot body
    box.filter(*out);
    cloud = out;
  }

  if (p.enable_range_filter && !cloud->empty()) {
    cloud = range_filter(*cloud, p.min_range, p.max_range);
  }

  // Rotate sensor-frame points into a gravity-aligned frame: R = Ry(pitch) * Rx(roll) is the
  // sensor's orientation relative to the level frame.
  Eigen::Affine3f level = Eigen::Affine3f::Identity();
  const bool tilt = p.enable_tilt_compensation &&
    (std::abs(p.lidar_roll_deg) > 1e-6 || std::abs(p.lidar_pitch_deg) > 1e-6);
  if (tilt) {
    level.rotate(
      Eigen::AngleAxisf(static_cast<float>(p.lidar_pitch_deg * kDegToRad), Eigen::Vector3f::UnitY()) *
      Eigen::AngleAxisf(static_cast<float>(p.lidar_roll_deg * kDegToRad), Eigen::Vector3f::UnitX()));
    if (!cloud->empty()) {
      auto out = std::make_shared<Cloud>();
      pcl::transformPointCloud(*cloud, *out, level);
      cloud = out;
    }
  }

  if (p.enable_height_filter && !cloud->empty()) {
    auto out = std::make_shared<Cloud>();
    pcl::PassThrough<pcl::PointXYZ> pass;
    pass.setInputCloud(cloud);
    pass.setFilterFieldName("z");
    pass.setFilterLimits(
      static_cast<float>(p.ground_clearance - p.lidar_height),
      static_cast<float>(p.max_height - p.lidar_height));
    pass.filter(*out);
    cloud = out;
  }

  if (p.enable_voxel_filter && !cloud->empty()) {
    auto out = std::make_shared<Cloud>();
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(cloud);
    const auto leaf = static_cast<float>(p.voxel_leaf_size);
    voxel.setLeafSize(leaf, leaf, leaf);
    voxel.filter(*out);
    cloud = out;
  }

  if (p.enable_sor_filter && !cloud->empty()) {
    auto out = std::make_shared<Cloud>();
    pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
    sor.setInputCloud(cloud);
    sor.setMeanK(p.sor_mean_k);
    sor.setStddevMulThresh(p.sor_stddev_mul_thresh);
    sor.filter(*out);
    cloud = out;
  }

  if (tilt && p.restore_sensor_frame && !cloud->empty()) {
    auto out = std::make_shared<Cloud>();
    pcl::transformPointCloud(*cloud, *out, level.inverse());
    cloud = out;
  }
  return cloud;
}

}  // namespace lidar_filter
