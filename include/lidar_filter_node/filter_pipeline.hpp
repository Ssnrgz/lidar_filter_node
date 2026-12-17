// ROS-independent LiDAR filtering pipeline. The node only converts messages and handles
// parameters; everything that decides which points survive lives here and is unit-tested.
#pragma once

#include <optional>
#include <string>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace lidar_filter
{

using Cloud = pcl::PointCloud<pcl::PointXYZ>;

struct FilterParams
{
  // Mounting angle compensation
  bool enable_tilt_compensation{false};
  bool restore_sensor_frame{true};
  double lidar_roll_deg{0.0};   // about +X
  double lidar_pitch_deg{0.0};  // about +Y, nose down is positive

  // Ground / ceiling removal, relative to the floor (sensor is lidar_height above it)
  bool enable_height_filter{true};
  double lidar_height{0.80};
  double ground_clearance{0.15};
  double max_height{2.20};

  // Radial range
  bool enable_range_filter{true};
  double min_range{0.40};
  double max_range{30.0};

  // Robot body box, removed (sensor frame)
  bool enable_ego_box_filter{false};
  double ego_min_x{-0.50};
  double ego_max_x{0.50};
  double ego_min_y{-0.40};
  double ego_max_y{0.40};
  double ego_min_z{-0.80};
  double ego_max_z{0.30};

  // Downsampling
  bool enable_voxel_filter{true};
  double voxel_leaf_size{0.05};

  // Statistical outlier removal
  bool enable_sor_filter{true};
  int sor_mean_k{50};
  double sor_stddev_mul_thresh{1.0};
};

/// Returns a human-readable reason if the parameters are inconsistent, std::nullopt if valid.
std::optional<std::string> validate(const FilterParams & params);

/// Runs the enabled stages in order: NaN removal, ego box, range, tilt levelling, height,
/// voxel grid, outlier removal, and (optionally) rotation back into the sensor frame.
/// The input is not modified. Precondition: validate(params) has no error.
Cloud::Ptr apply(const Cloud & input, const FilterParams & params);

}  // namespace lidar_filter
