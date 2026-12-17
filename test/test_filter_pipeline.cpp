#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include <Eigen/Geometry>
#include <pcl/common/transforms.h>

#include "lidar_filter_node/filter_pipeline.hpp"

using lidar_filter::Cloud;
using lidar_filter::FilterParams;

namespace
{
/// Every stage off: each test turns on only what it checks.
FilterParams none()
{
  FilterParams p;
  p.enable_tilt_compensation = false;
  p.enable_height_filter = false;
  p.enable_range_filter = false;
  p.enable_ego_box_filter = false;
  p.enable_voxel_filter = false;
  p.enable_sor_filter = false;
  return p;
}

Cloud cloud(std::initializer_list<pcl::PointXYZ> pts)
{
  Cloud c;
  for (const auto & p : pts) {
    c.push_back(p);
  }
  return c;
}

/// A dense square patch of the floor, `h` below the sensor, in the level frame.
Cloud floor_patch(float h, float half = 3.0f, float step = 0.1f)
{
  Cloud c;
  for (float x = -half; x <= half; x += step) {
    for (float y = -half; y <= half; y += step) {
      c.push_back({x, y, -h});
    }
  }
  return c;
}

bool contains(const Cloud & c, float x, float y, float z, float tol = 1e-4f)
{
  for (const auto & p : c) {
    if (std::abs(p.x - x) < tol && std::abs(p.y - y) < tol && std::abs(p.z - z) < tol) {
      return true;
    }
  }
  return false;
}
}  // namespace

TEST(Validate, AcceptsDefaults)
{
  EXPECT_FALSE(lidar_filter::validate(FilterParams{}).has_value());
}

TEST(Validate, RejectsInconsistentValues)
{
  const auto bad = [](auto mutate) {
      FilterParams p;
      mutate(p);
      return lidar_filter::validate(p).has_value();
    };
  EXPECT_TRUE(bad([](FilterParams & p) {p.lidar_height = -0.1;}));
  EXPECT_TRUE(bad([](FilterParams & p) {p.max_height = p.ground_clearance;}));
  EXPECT_TRUE(bad([](FilterParams & p) {p.min_range = -1.0;}));
  EXPECT_TRUE(bad([](FilterParams & p) {p.max_range = p.min_range;}));
  EXPECT_TRUE(bad([](FilterParams & p) {p.ego_min_y = p.ego_max_y;}));
  EXPECT_TRUE(bad([](FilterParams & p) {p.voxel_leaf_size = 0.0;}));
  EXPECT_TRUE(bad([](FilterParams & p) {p.voxel_leaf_size = std::nan("");}));
  EXPECT_TRUE(bad([](FilterParams & p) {p.sor_mean_k = 0;}));
  EXPECT_TRUE(bad([](FilterParams & p) {p.sor_stddev_mul_thresh = -1.0;}));
  EXPECT_TRUE(bad([](FilterParams & p) {p.lidar_pitch_deg = 90.0;}));
}

// Regression: pcl::removeNaNFromPointCloud() trusts is_dense and skips the check when it is
// true; drivers sometimes set it on clouds that do contain NaNs.
TEST(Pipeline, AllStagesOffKeepsFinitePointsOnlyEvenIfCloudClaimsDense)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  Cloud in = cloud({{1, 2, 3}, {nan, 0, 0}, {0, inf, 0}, {4, 5, 6}});
  in.is_dense = true;
  const auto out = lidar_filter::apply(in, none());
  ASSERT_EQ(out->size(), 2u);
  EXPECT_TRUE(contains(*out, 1, 2, 3));
  EXPECT_TRUE(contains(*out, 4, 5, 6));
}

TEST(Pipeline, EmptyInputIsFine)
{
  EXPECT_TRUE(lidar_filter::apply(Cloud{}, FilterParams{})->empty());
}

TEST(Pipeline, DoesNotModifyItsInput)
{
  const Cloud in = cloud({{0.1f, 0, 0}, {5, 0, 0}});
  auto p = none();
  p.enable_range_filter = true;
  lidar_filter::apply(in, p);
  EXPECT_EQ(in.size(), 2u);
}

TEST(Pipeline, RangeFilterKeepsAnnulusInclusive)
{
  auto p = none();
  p.enable_range_filter = true;
  p.min_range = 1.0;
  p.max_range = 10.0;
  const auto out = lidar_filter::apply(
    cloud({{0.5f, 0, 0}, {1.0f, 0, 0}, {0, 0, 5}, {3, 4, 0}, {10, 0, 0}, {0, 10.5f, 0}}), p);
  EXPECT_EQ(out->size(), 4u);
  EXPECT_FALSE(contains(*out, 0.5f, 0, 0));
  EXPECT_FALSE(contains(*out, 0, 10.5f, 0));
}

TEST(Pipeline, EgoBoxRemovesTheRobotBody)
{
  auto p = none();
  p.enable_ego_box_filter = true;
  const auto out = lidar_filter::apply(cloud({{0.2f, 0.1f, -0.3f}, {2, 0, 0}, {0, 1, 0}}), p);
  EXPECT_EQ(out->size(), 2u);
  EXPECT_FALSE(contains(*out, 0.2f, 0.1f, -0.3f));
}

TEST(Pipeline, HeightFilterRemovesGroundAndCeiling)
{
  auto p = none();
  p.enable_height_filter = true;
  p.lidar_height = 1.0;       // floor is at z = -1 in the sensor frame
  p.ground_clearance = 0.2;   // keep z >= -0.8
  p.max_height = 2.0;         // keep z <= +1.0
  const auto out = lidar_filter::apply(
    cloud({{3, 0, -1.0f}, {3, 0, -0.9f}, {3, 0, -0.5f}, {3, 0, 0.9f}, {3, 0, 1.5f}}), p);
  ASSERT_EQ(out->size(), 2u);
  EXPECT_TRUE(contains(*out, 3, 0, -0.5f));
  EXPECT_TRUE(contains(*out, 3, 0, 0.9f));
}

// The important property: with a forward-tilted sensor, the floor is not a horizontal plane in
// the sensor frame, so the height filter alone either keeps floor far ahead or cuts obstacles.
// After levelling with the sensor's true pitch, the whole floor is removed and an obstacle stays.
TEST(Pipeline, TiltCompensationLevelsATiltedFloor)
{
  const float h = 1.0f;
  const float pitch_deg = 10.0f;  // nose down
  const Eigen::Affine3f sensor_in_level(
    Eigen::AngleAxisf(pitch_deg * static_cast<float>(M_PI) / 180.0f, Eigen::Vector3f::UnitY()));

  Cloud world = floor_patch(h);
  world.push_back({2.0f, 0.0f, 0.0f});  // obstacle at sensor height, 2 m ahead
  Cloud sensor;
  pcl::transformPointCloud(world, sensor, sensor_in_level.inverse());

  auto p = none();
  p.enable_height_filter = true;
  p.lidar_height = h;
  p.ground_clearance = 0.1;
  p.max_height = 2.0;

  const auto uncompensated = lidar_filter::apply(sensor, p);
  EXPECT_GT(uncompensated->size(), 100u) << "the tilted floor should leak through";

  p.enable_tilt_compensation = true;
  p.lidar_pitch_deg = pitch_deg;
  p.restore_sensor_frame = false;
  const auto leveled = lidar_filter::apply(sensor, p);
  ASSERT_EQ(leveled->size(), 1u);
  EXPECT_TRUE(contains(*leveled, 2.0f, 0.0f, 0.0f, 1e-3f));

  p.restore_sensor_frame = true;
  const auto restored = lidar_filter::apply(sensor, p);
  ASSERT_EQ(restored->size(), 1u);
  const auto & s = sensor.back();  // the obstacle, back in the sensor frame
  EXPECT_TRUE(contains(*restored, s.x, s.y, s.z, 1e-3f));
}

TEST(Pipeline, TiltCompensationHandlesRollToo)
{
  const float h = 0.8f;
  const Eigen::Affine3f sensor_in_level(
    Eigen::AngleAxisf(-8.0f * static_cast<float>(M_PI) / 180.0f, Eigen::Vector3f::UnitY()) *
    Eigen::AngleAxisf(5.0f * static_cast<float>(M_PI) / 180.0f, Eigen::Vector3f::UnitX()));
  Cloud sensor;
  pcl::transformPointCloud(floor_patch(h), sensor, sensor_in_level.inverse());

  auto p = none();
  p.enable_height_filter = true;
  p.lidar_height = h;
  p.ground_clearance = 0.05;
  p.enable_tilt_compensation = true;
  p.lidar_roll_deg = 5.0;
  p.lidar_pitch_deg = -8.0;
  EXPECT_TRUE(lidar_filter::apply(sensor, p)->empty());
}

TEST(Pipeline, VoxelGridDownsamplesToOnePointPerCell)
{
  auto p = none();
  p.enable_voxel_filter = true;
  p.voxel_leaf_size = 1.0;
  Cloud in;
  for (int i = 0; i < 10; ++i) {
    in.push_back({0.1f + 0.05f * i, 0.5f, 0.5f});   // all in cell (0,0,0)
    in.push_back({5.1f + 0.05f * i, 0.5f, 0.5f});   // all in cell (5,0,0)
  }
  const auto out = lidar_filter::apply(in, p);
  EXPECT_EQ(out->size(), 2u);
}

TEST(Pipeline, OutlierRemovalDropsAnIsolatedPoint)
{
  auto p = none();
  p.enable_sor_filter = true;
  p.sor_mean_k = 8;
  p.sor_stddev_mul_thresh = 1.0;
  Cloud in = floor_patch(0.0f, 1.0f, 0.1f);
  in.push_back({20, 20, 20});
  const auto out = lidar_filter::apply(in, p);
  EXPECT_EQ(out->size(), in.size() - 1);
  EXPECT_FALSE(contains(*out, 20, 20, 20));
}
