#include "perception_pointcloud/obstacle_extractor.h"

#include <pcl/filters/crop_box.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/common/transforms.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <limits>

namespace perception_pointcloud
{
namespace
{

bool finitePoint(const pcl::PointXYZI& point)
{
  return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

bool fitCircle(const Cloud& cloud, const pcl::PointIndices& cluster,
               Eigen::Vector2d& center, double& radius, double& median_error)
{
  const std::size_t count = cluster.indices.size();
  if (count < 3)
    return false;

  Eigen::Vector2d origin = Eigen::Vector2d::Zero();
  for (int index : cluster.indices)
  {
    origin.x() += cloud.points[index].x;
    origin.y() += cloud.points[index].y;
  }
  origin /= static_cast<double>(count);

  Eigen::MatrixXd design(count, 3);
  Eigen::VectorXd target(count);
  for (std::size_t row = 0; row < count; ++row)
  {
    const auto& point = cloud.points[cluster.indices[row]];
    const double x = point.x - origin.x();
    const double y = point.y - origin.y();
    design(static_cast<Eigen::Index>(row), 0) = 2.0 * x;
    design(static_cast<Eigen::Index>(row), 1) = 2.0 * y;
    design(static_cast<Eigen::Index>(row), 2) = 1.0;
    target(static_cast<Eigen::Index>(row)) = x * x + y * y;
  }

  const auto decomposition = design.colPivHouseholderQr();
  if (decomposition.rank() < 3)
    return false;
  const Eigen::Vector3d solution = decomposition.solve(target);
  center = origin + solution.head<2>();
  const double radius_squared = solution.z() + solution.head<2>().squaredNorm();
  if (!std::isfinite(radius_squared) || radius_squared <= 0.0)
    return false;
  radius = std::sqrt(radius_squared);

  std::vector<double> errors;
  errors.reserve(count);
  for (int index : cluster.indices)
  {
    const auto& point = cloud.points[index];
    const Eigen::Vector2d delta(point.x, point.y);
    errors.push_back(std::abs((delta - center).norm() - radius));
  }
  const std::size_t middle = errors.size() / 2;
  std::nth_element(errors.begin(), errors.begin() + middle, errors.end());
  median_error = errors[middle];
  return std::isfinite(center.x()) && std::isfinite(center.y()) &&
         std::isfinite(radius) && std::isfinite(median_error);
}

}  // namespace

ObstacleExtractor::ObstacleExtractor(const ExtractorParams& params) : params_(params)
{
}

bool ObstacleExtractor::validate(std::string& error) const
{
  if (params_.roi_x_min >= params_.roi_x_max || params_.roi_y_min >= params_.roi_y_max)
    error = "point-cloud ROI must have positive area";
  else if (params_.min_point_height < 0.0 ||
           params_.min_point_height >= params_.max_point_height)
    error = "invalid point-height limits";
  else if (params_.min_range < 0.0 || params_.min_range >= params_.max_range)
    error = "invalid sensor range limits";
  else if (params_.voxel_leaf_size <= 0.0 || params_.cluster_tolerance <= 0.0)
    error = "voxel and cluster sizes must be positive";
  else if (params_.duplicate_center_distance < 0.0)
    error = "duplicate_center_distance must be non-negative";
  else if (params_.sor_mean_k < 2 || params_.sor_stddev <= 0.0)
    error = "invalid statistical-outlier settings";
  else if (params_.min_cluster_points < 3 || params_.max_input_points < 1)
    error = "invalid point-count limits";
  else if (params_.min_vertical_span < 0.0 || params_.min_height < 0.0 ||
           params_.min_height >= params_.max_height)
    error = "invalid cylinder height limits";
  else if (params_.min_radius <= 0.0 || params_.min_radius >= params_.max_radius)
    error = "invalid cylinder radius limits";
  else if (params_.max_cluster_diameter < 2.0 * params_.max_radius)
    error = "max_cluster_diameter is too small for allowed cylinders";
  else if (params_.max_radial_error <= 0.0)
    error = "max_radial_error must be positive";
  else if (params_.near_field_radius < 0.0 || params_.near_min_xy_span <= 0.0)
    error = "invalid near-field partial-arc limits";
  else
  {
    error.clear();
    return true;
  }
  return false;
}

bool ObstacleExtractor::extract(const Cloud& sensor_cloud,
                                const Eigen::Affine3f& map_from_sensor,
                                std::vector<Cylinder>& obstacles,
                                std::string& error,
                                ExtractionStats* stats) const
{
  obstacles.clear();
  error.clear();
  ExtractionStats local_stats;
  local_stats.input_points = sensor_cloud.size();
  const auto finish = [stats, &local_stats](bool success)
  {
    if (stats)
      *stats = local_stats;
    return success;
  };

  if (!sensor_cloud.empty() &&
      sensor_cloud.size() > static_cast<std::size_t>(params_.max_input_points))
  {
    error = "point count exceeds max_input_points";
    return finish(false);
  }
  if (sensor_cloud.empty())
    return finish(true);
  if (!map_from_sensor.matrix().allFinite())
  {
    error = "map-from-sensor transform contains non-finite values";
    return finish(false);
  }
  const Eigen::Vector3d sensor_position =
      map_from_sensor.cast<double>().translation();

  Cloud::Ptr range_filtered(new Cloud);
  range_filtered->reserve(sensor_cloud.size());
  std::size_t finite_count = 0;
  for (const auto& point : sensor_cloud.points)
  {
    if (!finitePoint(point))
      continue;
    ++finite_count;
    const double range = std::sqrt(point.x * point.x + point.y * point.y + point.z * point.z);
    if (range >= params_.min_range && range <= params_.max_range)
      range_filtered->push_back(point);
  }
  local_stats.finite_points = finite_count;
  if (finite_count == 0)
  {
    error = "scan contains no finite XYZ points";
    return finish(false);
  }
  local_stats.range_points = range_filtered->size();
  if (range_filtered->empty())
    return finish(true);

  // Reuse the stage-3 PCL pipeline: crop, voxel downsample, denoise, KdTree
  // Euclidean clustering. The mission-specific cylinder fit follows it.
  Cloud::Ptr mapped(new Cloud);
  pcl::transformPointCloud(*range_filtered, *mapped, map_from_sensor);

  Cloud::Ptr cropped(new Cloud);
  pcl::CropBox<pcl::PointXYZI> crop;
  crop.setInputCloud(mapped);
  crop.setMin(Eigen::Vector4f(
      params_.roi_x_min, params_.roi_y_min,
      params_.ground_z + params_.min_point_height, 1.0f));
  crop.setMax(Eigen::Vector4f(
      params_.roi_x_max, params_.roi_y_max,
      params_.ground_z + params_.max_point_height, 1.0f));
  crop.filter(*cropped);
  local_stats.roi_points = cropped->size();
  if (cropped->size() < static_cast<std::size_t>(params_.min_cluster_points))
    return finish(true);

  Cloud::Ptr downsampled(new Cloud);
  pcl::VoxelGrid<pcl::PointXYZI> voxel;
  voxel.setInputCloud(cropped);
  const float leaf = static_cast<float>(params_.voxel_leaf_size);
  voxel.setLeafSize(leaf, leaf, leaf);
  voxel.filter(*downsampled);
  local_stats.voxel_points = downsampled->size();
  if (downsampled->size() < static_cast<std::size_t>(params_.min_cluster_points))
    return finish(true);

  Cloud::Ptr denoised(new Cloud);
  if (params_.denoise_enabled)
  {
    pcl::StatisticalOutlierRemoval<pcl::PointXYZI> sor;
    sor.setInputCloud(downsampled);
    const int mean_k = std::min<int>(params_.sor_mean_k,
                                     static_cast<int>(downsampled->size()) - 1);
    sor.setMeanK(std::max(2, mean_k));
    sor.setStddevMulThresh(params_.sor_stddev);
    sor.filter(*denoised);
  }
  else
  {
    *denoised = *downsampled;
  }
  local_stats.denoised_points = denoised->size();
  if (denoised->size() < static_cast<std::size_t>(params_.min_cluster_points))
    return finish(true);

  pcl::search::KdTree<pcl::PointXYZI>::Ptr tree(
      new pcl::search::KdTree<pcl::PointXYZI>);
  tree->setInputCloud(denoised);
  pcl::EuclideanClusterExtraction<pcl::PointXYZI> extraction;
  extraction.setInputCloud(denoised);
  extraction.setSearchMethod(tree);
  extraction.setClusterTolerance(params_.cluster_tolerance);
  extraction.setMinClusterSize(params_.min_cluster_points);
  extraction.setMaxClusterSize(params_.max_input_points);
  std::vector<pcl::PointIndices> clusters;
  extraction.extract(clusters);
  local_stats.clusters = clusters.size();

  for (const auto& cluster : clusters)
  {
    float min_z = std::numeric_limits<float>::max();
    float max_z = std::numeric_limits<float>::lowest();
    float min_x = std::numeric_limits<float>::max();
    float max_x = std::numeric_limits<float>::lowest();
    float min_y = std::numeric_limits<float>::max();
    float max_y = std::numeric_limits<float>::lowest();
    double sum_x = 0.0;
    double sum_y = 0.0;
    std::vector<float> heights;
    heights.reserve(cluster.indices.size());
    for (int index : cluster.indices)
    {
      const auto& point = denoised->points[index];
      min_z = std::min(min_z, point.z);
      max_z = std::max(max_z, point.z);
      min_x = std::min(min_x, point.x);
      max_x = std::max(max_x, point.x);
      min_y = std::min(min_y, point.y);
      max_y = std::max(max_y, point.y);
      sum_x += point.x;
      sum_y += point.y;
      heights.push_back(point.z);
    }
    if (max_x - min_x > params_.max_cluster_diameter ||
        max_y - min_y > params_.max_cluster_diameter)
      continue;

    const double count = static_cast<double>(cluster.indices.size());
    const double centroid_x = sum_x / count;
    const double centroid_y = sum_y / count;
    Eigen::Matrix<double, 3, 1> centroid;
    centroid << centroid_x, centroid_y, 0.5 * (min_z + max_z);
    const double centroid_range = (centroid - sensor_position).norm();
    const double xy_span = std::max(max_x - min_x, max_y - min_y);
    const bool near_field =
        params_.near_field_radius > 0.0 && centroid_range <= params_.near_field_radius;
    const bool vertical_span_ok =
        max_z - min_z >= params_.min_vertical_span;
    if (!vertical_span_ok &&
        !(near_field && xy_span >= params_.near_min_xy_span))
      continue;

    Eigen::Vector2d center;
    double radius = 0.0;
    double radial_error = 0.0;
    if (!fitCircle(*denoised, cluster, center, radius, radial_error) ||
        radius < params_.min_radius || radius > params_.max_radius ||
        center.x() < params_.roi_x_min || center.x() > params_.roi_x_max ||
        center.y() < params_.roi_y_min || center.y() > params_.roi_y_max)
      continue;

    const bool radial_error_ok = radial_error <= params_.max_radial_error;
    const bool near_partial_arc =
        near_field && xy_span >= params_.near_min_xy_span &&
        (!vertical_span_ok || !radial_error_ok);
    if (!radial_error_ok && !near_partial_arc)
      continue;
    if (near_partial_arc)
    {
      radius = std::max(radius, 0.5 * xy_span);
      if (radius > params_.max_radius)
        continue;
    }

    const std::size_t height_index = static_cast<std::size_t>(
        std::floor(0.98 * static_cast<double>(heights.size() - 1)));
    std::nth_element(heights.begin(), heights.begin() + height_index, heights.end());
    const double height = heights[height_index] - params_.ground_z;
    if (height < params_.min_height || height > params_.max_height)
      continue;

    Cylinder cylinder;
    cylinder.x = center.x();
    cylinder.y = center.y();
    cylinder.z = params_.ground_z;
    cylinder.radius = radius;
    cylinder.height = height;
    cylinder.point_count = cluster.indices.size();

    bool merged = false;
    if (params_.duplicate_center_distance > 0.0)
    {
      for (auto& existing : obstacles)
      {
        const double distance = std::hypot(existing.x - cylinder.x, existing.y - cylinder.y);
        if (distance > params_.duplicate_center_distance)
          continue;
        const double total_points = static_cast<double>(existing.point_count + cylinder.point_count);
        const double existing_weight = existing.point_count / total_points;
        const double cylinder_weight = cylinder.point_count / total_points;
        existing.x = existing_weight * existing.x + cylinder_weight * cylinder.x;
        existing.y = existing_weight * existing.y + cylinder_weight * cylinder.y;
        existing.radius = existing_weight * existing.radius + cylinder_weight * cylinder.radius;
        existing.height = std::max(existing.height, cylinder.height);
        existing.point_count += cylinder.point_count;
        merged = true;
        break;
      }
    }
    if (!merged)
    {
      obstacles.push_back(cylinder);
      if (near_partial_arc)
        ++local_stats.near_field_obstacles;
    }
  }

  std::sort(obstacles.begin(), obstacles.end(),
            [](const Cylinder& lhs, const Cylinder& rhs)
            {
              if (lhs.x != rhs.x)
                return lhs.x < rhs.x;
              return lhs.y < rhs.y;
            });
  local_stats.accepted_obstacles = obstacles.size();
  return finish(true);
}

}  // namespace perception_pointcloud
