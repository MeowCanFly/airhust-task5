#include "perception_pointcloud/obstacle_extractor.h"

#include <gtest/gtest.h>
#include <pcl/common/transforms.h>

#include <cmath>
#include <limits>

namespace perception_pointcloud
{
namespace
{

void addCylinder(Cloud& cloud, double x, double y)
{
  for (int angle_index = 0; angle_index < 32; ++angle_index)
  {
    const double angle = 6.283185307179586 * angle_index / 32.0;
    for (int level = 0; level < 20; ++level)
    {
      pcl::PointXYZI point;
      point.x = x + 0.1 * std::cos(angle);
      point.y = y + 0.1 * std::sin(angle);
      point.z = 0.02 + 1.48 * level / 19.0;
      point.intensity = 50.0;
      cloud.push_back(point);
    }
  }
}

void addGround(Cloud& cloud)
{
  for (int x_index = 0; x_index < 15; ++x_index)
  {
    for (int y_index = 0; y_index < 15; ++y_index)
    {
      pcl::PointXYZI point;
      point.x = 0.5 + x_index * 0.4;
      point.y = -1.8 + y_index * 0.4;
      point.z = 0.0;
      point.intensity = 5.0;
      cloud.push_back(point);
    }
  }
}

void addWall(Cloud& cloud)
{
  for (int y_index = 0; y_index < 20; ++y_index)
  {
    for (int z_index = 0; z_index < 20; ++z_index)
    {
      pcl::PointXYZI point;
      point.x = 6.2;
      point.y = 0.5 * y_index;
      point.z = 0.1 * z_index;
      point.intensity = 50.0;
      cloud.push_back(point);
    }
  }
}

TEST(ObstacleExtractor, FindsCylindersAndRejectsSceneGeometry)
{
  Cloud cloud;
  addGround(cloud);
  addWall(cloud);
  addCylinder(cloud, 4.0, 1.0);
  addCylinder(cloud, 2.0, 0.0);
  const float nan = std::numeric_limits<float>::quiet_NaN();
  pcl::PointXYZI invalid;
  invalid.x = invalid.y = invalid.z = nan;
  cloud.push_back(invalid);

  ObstacleExtractor extractor;
  std::vector<Cylinder> obstacles;
  std::string error;
  ASSERT_TRUE(extractor.extract(cloud, Eigen::Affine3f::Identity(), obstacles, error))
      << error;
  ASSERT_EQ(2u, obstacles.size());

  EXPECT_NEAR(2.0, obstacles[0].x, 0.03);
  EXPECT_NEAR(0.0, obstacles[0].y, 0.03);
  EXPECT_NEAR(4.0, obstacles[1].x, 0.03);
  EXPECT_NEAR(1.0, obstacles[1].y, 0.03);
  for (const auto& obstacle : obstacles)
  {
    EXPECT_NEAR(0.1, obstacle.radius, 0.025);
    EXPECT_NEAR(1.5, obstacle.height, 0.10);
    EXPECT_DOUBLE_EQ(0.0, obstacle.z);
    EXPECT_GT(obstacle.point_count, 20u);
  }
}

TEST(ObstacleExtractor, AppliesFullMapTransform)
{
  Cloud map_cloud;
  addCylinder(map_cloud, 2.0, 0.0);
  Eigen::Affine3f map_from_sensor = Eigen::Affine3f::Identity();
  map_from_sensor.translate(Eigen::Vector3f(0.4, -0.2, 1.1));
  map_from_sensor.rotate(Eigen::AngleAxisf(0.7f, Eigen::Vector3f::UnitZ()));
  map_from_sensor.rotate(Eigen::AngleAxisf(-0.1f, Eigen::Vector3f::UnitY()));
  Cloud sensor_cloud;
  pcl::transformPointCloud(map_cloud, sensor_cloud, map_from_sensor.inverse());

  ObstacleExtractor extractor;
  std::vector<Cylinder> obstacles;
  std::string error;
  ASSERT_TRUE(extractor.extract(sensor_cloud, map_from_sensor, obstacles, error)) << error;
  ASSERT_EQ(1u, obstacles.size());
  EXPECT_NEAR(2.0, obstacles[0].x, 0.03);
  EXPECT_NEAR(0.0, obstacles[0].y, 0.03);
  EXPECT_NEAR(0.1, obstacles[0].radius, 0.025);
}

TEST(ObstacleExtractor, ExtractsCloseRangeCylinderBelowPreviousCutoff)
{
  // Every return in this fixture is closer than the old 0.25 m range floor.
  // The test models the collision-adjacent upper section of a pillar.
  ExtractorParams params;
  params.roi_x_min = -0.05;
  params.roi_x_max = 0.20;
  params.roi_y_min = -0.10;
  params.roi_y_max = 0.10;
  params.ground_z = 0.0;
  params.min_point_height = 0.02;
  params.max_point_height = 0.20;
  params.min_vertical_span = 0.08;
  params.min_height = 0.05;
  params.max_height = 0.20;

  Cloud cloud;
  for (int angle_index = 0; angle_index < 96; ++angle_index)
  {
    const double angle = 6.283185307179586 * angle_index / 96.0;
    for (int level = 0; level < 9; ++level)
    {
      pcl::PointXYZI point;
      point.x = 0.08 + 0.06 * std::cos(angle);
      point.y = 0.06 * std::sin(angle);
      point.z = 0.05 + 0.10 * level / 8.0;
      point.intensity = 50.0;
      cloud.push_back(point);
    }
  }

  ObstacleExtractor extractor(params);
  std::vector<Cylinder> obstacles;
  std::string error;
  ExtractionStats stats;
  ASSERT_TRUE(extractor.extract(cloud, Eigen::Affine3f::Identity(), obstacles,
                                error, &stats)) << error;
  ASSERT_EQ(1u, obstacles.size());
  EXPECT_NEAR(0.08, obstacles[0].x, 0.01);
  EXPECT_NEAR(0.0, obstacles[0].y, 0.01);
  EXPECT_NEAR(0.06, obstacles[0].radius, 0.02);
  EXPECT_EQ(cloud.size(), stats.input_points);
  EXPECT_EQ(cloud.size(), stats.finite_points);
  EXPECT_EQ(cloud.size(), stats.range_points);
  EXPECT_GT(stats.roi_points, 0u);
  EXPECT_GT(stats.denoised_points, 0u);
  EXPECT_EQ(1u, stats.accepted_obstacles);
}

TEST(ObstacleExtractor, ExtractsNearFieldSingleRingArc)
{
  ExtractorParams params;
  params.roi_x_min = 0.10;
  params.roi_x_max = 0.50;
  params.roi_y_min = -0.20;
  params.roi_y_max = 0.20;
  params.min_height = 0.05;
  params.denoise_enabled = false;
  params.voxel_leaf_size = 0.01;

  Cloud cloud;
  for (int index = 0; index < 25; ++index)
  {
    const double angle = -0.55 + 1.10 * index / 24.0;
    pcl::PointXYZI point;
    point.x = 0.30 + 0.10 * std::cos(angle);
    point.y = 0.10 * std::sin(angle);
    point.z = 0.20;
    point.intensity = 50.0;
    cloud.push_back(point);
  }

  ObstacleExtractor extractor(params);
  std::vector<Cylinder> obstacles;
  std::string error;
  ExtractionStats stats;
  ASSERT_TRUE(extractor.extract(cloud, Eigen::Affine3f::Identity(), obstacles,
                                error, &stats)) << error;
  EXPECT_EQ(cloud.size(), stats.range_points);
  EXPECT_EQ(cloud.size(), stats.roi_points);
  EXPECT_GT(stats.voxel_points, 0u);
  EXPECT_GT(stats.denoised_points, 0u);
  EXPECT_GT(stats.clusters, 0u);
  EXPECT_EQ(1u, obstacles.size());
  EXPECT_NEAR(0.30, obstacles[0].x, 0.01);
  EXPECT_NEAR(0.0, obstacles[0].y, 0.01);
  EXPECT_NEAR(0.10, obstacles[0].radius, 0.01);
  EXPECT_EQ(1u, stats.near_field_obstacles);
}

TEST(ObstacleExtractor, DoesNotApplyNearFieldArcToDistantCluster)
{
  ExtractorParams params;
  params.roi_x_min = 1.90;
  params.roi_x_max = 2.30;
  params.roi_y_min = -0.20;
  params.roi_y_max = 0.20;
  params.min_height = 0.05;

  Cloud cloud;
  for (int index = 0; index < 25; ++index)
  {
    const double angle = -0.55 + 1.10 * index / 24.0;
    pcl::PointXYZI point;
    point.x = 2.10 + 0.10 * std::cos(angle);
    point.y = 0.10 * std::sin(angle);
    point.z = 0.20;
    point.intensity = 50.0;
    cloud.push_back(point);
  }

  ObstacleExtractor extractor(params);
  std::vector<Cylinder> obstacles;
  std::string error;
  ExtractionStats stats;
  EXPECT_TRUE(extractor.extract(cloud, Eigen::Affine3f::Identity(), obstacles,
                                error, &stats)) << error;
  EXPECT_TRUE(obstacles.empty());
  EXPECT_EQ(0u, stats.near_field_obstacles);
}

TEST(ObstacleExtractor, FitsOneSidedCylinderArc)
{
  Cloud cloud;
  for (int angle_index = 0; angle_index < 20; ++angle_index)
  {
    const double angle = -1.0 + 2.0 * angle_index / 19.0;
    for (int level = 0; level < 18; ++level)
    {
      pcl::PointXYZI point;
      point.x = 3.0 + 0.1 * std::cos(angle);
      point.y = 0.5 + 0.1 * std::sin(angle);
      point.z = 0.03 + 1.47 * level / 17.0;
      point.intensity = 50.0;
      cloud.push_back(point);
    }
  }

  ObstacleExtractor extractor;
  std::vector<Cylinder> obstacles;
  std::string error;
  ASSERT_TRUE(extractor.extract(cloud, Eigen::Affine3f::Identity(), obstacles, error))
      << error;
  ASSERT_EQ(1u, obstacles.size());
  EXPECT_NEAR(3.0, obstacles[0].x, 0.04);
  EXPECT_NEAR(0.5, obstacles[0].y, 0.04);
  EXPECT_NEAR(0.1, obstacles[0].radius, 0.03);
}

TEST(ObstacleExtractor, MergesVerticallyFragmentedCylinder)
{
  Cloud complete;
  addCylinder(complete, 3.0, 0.5);
  Cloud fragmented;
  for (const auto& point : complete)
  {
    if (point.z < 0.55 || point.z > 0.90)
      fragmented.push_back(point);
  }

  ExtractorParams split_params;
  split_params.duplicate_center_distance = 0.0;
  ObstacleExtractor split_extractor(split_params);
  std::vector<Cylinder> split_obstacles;
  std::string error;
  ASSERT_TRUE(split_extractor.extract(
      fragmented, Eigen::Affine3f::Identity(), split_obstacles, error)) << error;
  ASSERT_EQ(2u, split_obstacles.size());

  ObstacleExtractor extractor;
  std::vector<Cylinder> obstacles;
  ASSERT_TRUE(extractor.extract(fragmented, Eigen::Affine3f::Identity(), obstacles, error))
      << error;
  ASSERT_EQ(1u, obstacles.size());
  EXPECT_NEAR(3.0, obstacles[0].x, 0.03);
  EXPECT_NEAR(0.5, obstacles[0].y, 0.03);
  EXPECT_NEAR(0.1, obstacles[0].radius, 0.025);
  EXPECT_NEAR(1.5, obstacles[0].height, 0.10);
}

TEST(ObstacleExtractor, KeepsDistinctColumnsSeparated)
{
  Cloud cloud;
  addCylinder(cloud, 2.0, 0.0);
  addCylinder(cloud, 2.5, 0.0);
  ObstacleExtractor extractor;
  std::vector<Cylinder> obstacles;
  std::string error;
  ASSERT_TRUE(extractor.extract(cloud, Eigen::Affine3f::Identity(), obstacles, error))
      << error;
  EXPECT_EQ(2u, obstacles.size());
}

TEST(ObstacleExtractor, CanDisableStatisticalDenoising)
{
  Cloud cloud;
  addCylinder(cloud, 2.0, 0.0);
  ExtractorParams params;
  params.denoise_enabled = false;
  ObstacleExtractor extractor(params);
  std::vector<Cylinder> obstacles;
  std::string error;
  ASSERT_TRUE(extractor.extract(cloud, Eigen::Affine3f::Identity(), obstacles, error))
      << error;
  ASSERT_EQ(1u, obstacles.size());
  EXPECT_NEAR(2.0, obstacles[0].x, 0.03);
  EXPECT_NEAR(0.0, obstacles[0].y, 0.03);
}

TEST(ObstacleExtractor, EmptyScanIsValid)
{
  Cloud cloud;
  ObstacleExtractor extractor;
  std::vector<Cylinder> obstacles;
  std::string error;
  EXPECT_TRUE(extractor.extract(cloud, Eigen::Affine3f::Identity(), obstacles, error));
  EXPECT_TRUE(obstacles.empty());
  EXPECT_TRUE(error.empty());
}

TEST(ObstacleExtractor, WhollyInvalidScanFailsClosed)
{
  Cloud cloud;
  const float nan = std::numeric_limits<float>::quiet_NaN();
  pcl::PointXYZI invalid;
  invalid.x = invalid.y = invalid.z = nan;
  cloud.points.assign(10, invalid);
  cloud.width = 10;
  cloud.height = 1;
  cloud.is_dense = false;

  ObstacleExtractor extractor;
  std::vector<Cylinder> obstacles;
  std::string error;
  EXPECT_FALSE(extractor.extract(cloud, Eigen::Affine3f::Identity(), obstacles, error));
  EXPECT_TRUE(obstacles.empty());
  EXPECT_FALSE(error.empty());
}

TEST(ObstacleExtractor, RejectsInvalidParameters)
{
  ExtractorParams params;
  params.max_radius = 0.2;
  params.max_cluster_diameter = 0.3;
  ObstacleExtractor extractor(params);
  std::string error;
  EXPECT_FALSE(extractor.validate(error));
  EXPECT_FALSE(error.empty());
}

}  // namespace
}  // namespace perception_pointcloud

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
