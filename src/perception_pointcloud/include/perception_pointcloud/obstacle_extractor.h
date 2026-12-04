#ifndef PERCEPTION_POINTCLOUD_OBSTACLE_EXTRACTOR_H
#define PERCEPTION_POINTCLOUD_OBSTACLE_EXTRACTOR_H

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <Eigen/Geometry>

#include <cstddef>
#include <string>
#include <vector>

namespace perception_pointcloud
{

using Cloud = pcl::PointCloud<pcl::PointXYZI>;

struct ExtractorParams
{
  double roi_x_min = 0.5;
  double roi_x_max = 6.5;
  double roi_y_min = -1.9;
  double roi_y_max = 3.9;
  double ground_z = 0.0;
  double min_point_height = 0.05;
  double max_point_height = 1.65;
  double min_range = 0.05;
  double max_range = 25.0;
  double voxel_leaf_size = 0.03;
  bool denoise_enabled = true;
  int sor_mean_k = 12;
  double sor_stddev = 1.0;
  double cluster_tolerance = 0.22;
  double duplicate_center_distance = 0.30;
  int min_cluster_points = 8;
  double min_vertical_span = 0.30;
  double min_height = 0.40;
  double max_height = 1.80;
  double min_radius = 0.04;
  double max_radius = 0.25;
  double max_cluster_diameter = 0.70;
  double max_radial_error = 0.05;
  // Close pillars can collapse to one horizontal Livox ring. Only clusters
  // near the sensor may bypass the normal vertical-span/radial-residual gates.
  double near_field_radius = 0.80;
  double near_min_xy_span = 0.05;
  int max_input_points = 250000;
};

struct Cylinder
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double radius = 0.0;
  double height = 0.0;
  std::size_t point_count = 0;
};

struct ExtractionStats
{
  std::size_t input_points = 0;
  std::size_t finite_points = 0;
  std::size_t range_points = 0;
  std::size_t roi_points = 0;
  std::size_t voxel_points = 0;
  std::size_t denoised_points = 0;
  std::size_t clusters = 0;
  std::size_t accepted_obstacles = 0;
  std::size_t near_field_obstacles = 0;
};

class ObstacleExtractor
{
public:
  explicit ObstacleExtractor(const ExtractorParams& params = ExtractorParams());

  bool validate(std::string& error) const;

  // Empty input is a valid scan with no obstacles. Non-empty input without any
  // finite XYZ return is malformed and returns false.
  bool extract(const Cloud& sensor_cloud, const Eigen::Affine3f& map_from_sensor,
               std::vector<Cylinder>& obstacles, std::string& error,
               ExtractionStats* stats = nullptr) const;

private:
  ExtractorParams params_;
};

}  // namespace perception_pointcloud

#endif  // PERCEPTION_POINTCLOUD_OBSTACLE_EXTRACTOR_H
