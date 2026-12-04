#include "perception_pointcloud/obstacle_extractor.h"

#include <geometry_msgs/PoseStamped.h>
#include <livox_ros_driver2/CustomMsg.h>
#include <mission_msgs/Obstacle.h>
#include <mission_msgs/ObstacleArray.h>
#include <ros/ros.h>

#include <Eigen/Geometry>

#include <cmath>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

namespace perception_pointcloud
{

class PointcloudNode
{
public:
  PointcloudNode(ros::NodeHandle& nh, ros::NodeHandle& pnh) : pnh_(pnh)
  {
    loadParameters();
    extractor_.reset(new ObstacleExtractor(params_));

    const std::string cloud_topic = pnh_.param<std::string>("cloud_topic", "/livox/lidar");
    const std::string pose_topic =
        pnh_.param<std::string>("pose_topic", "/mavros/local_position/pose");
    const std::string output_topic =
        pnh_.param<std::string>("output_topic", "/pointcloud/obstacles");

    publisher_ = nh.advertise<mission_msgs::ObstacleArray>(output_topic, 2);
    pose_subscriber_ = nh.subscribe(pose_topic, 2, &PointcloudNode::poseCallback, this);
    cloud_subscriber_ = nh.subscribe(cloud_topic, 1, &PointcloudNode::cloudCallback, this);
    timer_ = pnh_.createTimer(ros::Duration(1.0 / publish_rate_),
                              &PointcloudNode::publishCallback, this);

    ROS_INFO_STREAM("pointcloud: " << cloud_topic << " -> " << output_topic
                                   << ", sensor frame filter="
                                   << (sensor_frame_.empty() ? "disabled" : sensor_frame_));
  }

private:
  void loadParameters()
  {
#define LOAD_PARAM(name) pnh_.param(#name, params_.name, params_.name)
    LOAD_PARAM(roi_x_min);
    LOAD_PARAM(roi_x_max);
    LOAD_PARAM(roi_y_min);
    LOAD_PARAM(roi_y_max);
    LOAD_PARAM(ground_z);
    LOAD_PARAM(min_point_height);
    LOAD_PARAM(max_point_height);
    LOAD_PARAM(min_range);
    LOAD_PARAM(max_range);
    LOAD_PARAM(voxel_leaf_size);
    LOAD_PARAM(denoise_enabled);
    LOAD_PARAM(sor_mean_k);
    LOAD_PARAM(sor_stddev);
    LOAD_PARAM(cluster_tolerance);
    LOAD_PARAM(duplicate_center_distance);
    LOAD_PARAM(min_cluster_points);
    LOAD_PARAM(min_vertical_span);
    LOAD_PARAM(min_height);
    LOAD_PARAM(max_height);
    LOAD_PARAM(min_radius);
    LOAD_PARAM(max_radius);
    LOAD_PARAM(max_cluster_diameter);
    LOAD_PARAM(max_radial_error);
    LOAD_PARAM(max_input_points);
#undef LOAD_PARAM

    map_frame_ = pnh_.param<std::string>("map_frame", "map");
    sensor_frame_ = pnh_.param<std::string>("sensor_frame", "laser_livox");
    pnh_.param("input_timeout", input_timeout_, 0.40);
    pnh_.param("pose_timeout", pose_timeout_, 0.50);
    pnh_.param("publish_rate", publish_rate_, 10.0);
    if (input_timeout_ <= 0.0 || pose_timeout_ <= 0.0 || publish_rate_ <= 0.0)
      throw std::invalid_argument("timeouts and publish_rate must be positive");

    std::string error;
    ObstacleExtractor validator(params_);
    if (!validator.validate(error))
      throw std::invalid_argument(error);

    const std::vector<double> default_xyz{-0.025, 0.0, 0.13};
    const std::vector<double> default_rpy{0.0, 0.0, 0.0};
    std::vector<double> sensor_xyz;
    std::vector<double> sensor_rpy;
    pnh_.param("sensor_xyz", sensor_xyz, default_xyz);
    pnh_.param("sensor_rpy", sensor_rpy, default_rpy);
    if (sensor_xyz.size() != 3 || sensor_rpy.size() != 3)
      throw std::invalid_argument("sensor_xyz and sensor_rpy must each contain three values");

    base_from_sensor_ = Eigen::Affine3d::Identity();
    base_from_sensor_.translate(Eigen::Vector3d(
        sensor_xyz[0], sensor_xyz[1], sensor_xyz[2]));
    base_from_sensor_.rotate(Eigen::AngleAxisd(sensor_rpy[2], Eigen::Vector3d::UnitZ()));
    base_from_sensor_.rotate(Eigen::AngleAxisd(sensor_rpy[1], Eigen::Vector3d::UnitY()));
    base_from_sensor_.rotate(Eigen::AngleAxisd(sensor_rpy[0], Eigen::Vector3d::UnitX()));
    if (!base_from_sensor_.matrix().allFinite())
      throw std::invalid_argument("sensor extrinsic contains non-finite values");
  }

  void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pose_ = msg;
  }

  Eigen::Affine3f mapFromSensor(const ros::Time& stamp) const
  {
    geometry_msgs::PoseStamped::ConstPtr pose;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      pose = pose_;
    }
    if (!pose)
      throw std::runtime_error("no MAVROS map pose received");
    if (!pose->header.frame_id.empty() && pose->header.frame_id != map_frame_)
      throw std::runtime_error("MAVROS pose frame is not " + map_frame_);
    if (pose->header.stamp.isZero())
      throw std::runtime_error("MAVROS pose has zero timestamp");
    const double pose_age = std::fabs((stamp - pose->header.stamp).toSec());
    if (pose_age > pose_timeout_)
      throw std::runtime_error("MAVROS pose is too far from scan time");

    const auto& position = pose->pose.position;
    const auto& orientation = pose->pose.orientation;
    Eigen::Quaterniond quaternion(
        orientation.w, orientation.x, orientation.y, orientation.z);
    const Eigen::Vector3d translation(position.x, position.y, position.z);
    if (!quaternion.coeffs().allFinite() || quaternion.squaredNorm() < 1e-12)
      throw std::runtime_error("MAVROS pose quaternion is invalid");
    if (!translation.allFinite())
      throw std::runtime_error("MAVROS pose position is invalid");
    quaternion.normalize();

    Eigen::Affine3d map_from_base = Eigen::Affine3d::Identity();
    map_from_base.translate(translation);
    map_from_base.rotate(quaternion);
    return (map_from_base * base_from_sensor_).cast<float>();
  }

  mission_msgs::ObstacleArray invalidOutput(const ros::Time& stamp) const
  {
    mission_msgs::ObstacleArray output;
    output.header.stamp = stamp;
    output.header.frame_id = map_frame_;
    output.valid = false;
    return output;
  }

  void cloudCallback(const livox_ros_driver2::CustomMsg::ConstPtr& msg)
  {
    const ros::Time received_at = ros::Time::now();
    ros::Time stamp = msg->header.stamp;
    if (stamp.isZero())
    {
      stamp = received_at;
      ROS_WARN_THROTTLE(5.0, "pointcloud: replacing zero scan timestamp");
    }

    mission_msgs::ObstacleArray output;
    std::string error;
    ExtractionStats stats;
    try
    {
      if (!sensor_frame_.empty() && !msg->header.frame_id.empty() &&
          msg->header.frame_id != sensor_frame_)
        throw std::runtime_error("unexpected scan frame: " + msg->header.frame_id);
      if (msg->point_num != 0 && msg->point_num != msg->points.size())
        throw std::runtime_error("point_num does not match the points array");
      if (msg->points.size() > static_cast<std::size_t>(params_.max_input_points))
        throw std::runtime_error("point count exceeds max_input_points");

      const Eigen::Affine3f map_from_sensor = mapFromSensor(stamp);
      Cloud cloud;
      cloud.reserve(msg->points.size());
      for (const auto& source : msg->points)
      {
        pcl::PointXYZI point;
        point.x = source.x;
        point.y = source.y;
        point.z = source.z;
        point.intensity = source.reflectivity;
        cloud.push_back(point);
      }
      cloud.is_dense = false;

      std::vector<Cylinder> cylinders;
      if (!extractor_->extract(cloud, map_from_sensor, cylinders, error, &stats))
        throw std::runtime_error(error);

      output.header.stamp = stamp;
      output.header.frame_id = map_frame_;
      output.valid = true;
      output.obstacles.reserve(cylinders.size());
      for (const auto& cylinder : cylinders)
      {
        mission_msgs::Obstacle obstacle;
        obstacle.center.x = cylinder.x;
        obstacle.center.y = cylinder.y;
        obstacle.center.z = cylinder.z;
        obstacle.radius = cylinder.radius;
        obstacle.height = cylinder.height;
        output.obstacles.push_back(obstacle);
      }
    }
    catch (const std::exception& exception)
    {
      output = invalidOutput(stamp);
      error = exception.what();
    }

    {
      std::lock_guard<std::mutex> lock(mutex_);
      latest_output_ = output;
      last_received_at_ = received_at;
      has_received_ = true;
    }

    if (output.valid)
    {
      if (last_logged_valid_ != 1)
        ROS_INFO("pointcloud: valid scan stream established");
      last_logged_valid_ = 1;
      ROS_INFO_THROTTLE(
          2.0,
          "pointcloud: %zu cylinders, input=%zu finite=%zu range=%zu "
          "roi=%zu voxel=%zu denoised=%zu clusters=%zu near_partial=%zu",
          output.obstacles.size(), stats.input_points, stats.finite_points,
          stats.range_points, stats.roi_points, stats.voxel_points,
          stats.denoised_points, stats.clusters,
          stats.near_field_obstacles);
    }
    else
    {
      if (last_logged_valid_ != 0)
        ROS_WARN("pointcloud: scan invalid: %s (input=%zu finite=%zu range=%zu "
                 "roi=%zu voxel=%zu denoised=%zu clusters=%zu "
                 "near_partial=%zu)",
                 error.c_str(), stats.input_points, stats.finite_points,
                 stats.range_points, stats.roi_points, stats.voxel_points,
                 stats.denoised_points, stats.clusters,
                 stats.near_field_obstacles);
      last_logged_valid_ = 0;
      ROS_WARN_THROTTLE(2.0,
                        "pointcloud: scan invalid: %s (input=%zu finite=%zu "
                        "range=%zu roi=%zu voxel=%zu denoised=%zu clusters=%zu "
                        "near_partial=%zu)",
                        error.c_str(), stats.input_points, stats.finite_points,
                        stats.range_points, stats.roi_points, stats.voxel_points,
                        stats.denoised_points, stats.clusters,
                        stats.near_field_obstacles);
    }
  }

  void publishCallback(const ros::TimerEvent&)
  {
    const ros::Time now = ros::Time::now();
    mission_msgs::ObstacleArray output;
    ros::Time received_at;
    bool has_received = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      output = latest_output_;
      received_at = last_received_at_;
      has_received = has_received_;
    }

    if (!has_received)
    {
      output = invalidOutput(now);
      ROS_WARN_THROTTLE(5.0, "pointcloud: waiting for Livox input");
    }
    else
    {
      const double age = (now - received_at).toSec();
      if (age > input_timeout_ || age < -0.05)
      {
        output = invalidOutput(now);
        if (age < -0.05)
          ROS_WARN_THROTTLE(2.0, "pointcloud: ROS time moved backwards");
        else
          ROS_WARN_THROTTLE(2.0, "pointcloud: Livox input stopped for %.3f s", age);
      }
    }
    publisher_.publish(output);
  }

  ros::NodeHandle& pnh_;
  ExtractorParams params_;
  std::unique_ptr<ObstacleExtractor> extractor_;
  Eigen::Affine3d base_from_sensor_ = Eigen::Affine3d::Identity();
  std::string map_frame_ = "map";
  std::string sensor_frame_;
  double input_timeout_ = 0.40;
  double pose_timeout_ = 0.50;
  double publish_rate_ = 10.0;

  ros::Publisher publisher_;
  ros::Subscriber pose_subscriber_;
  ros::Subscriber cloud_subscriber_;
  ros::Timer timer_;

  mutable std::mutex mutex_;
  geometry_msgs::PoseStamped::ConstPtr pose_;
  mission_msgs::ObstacleArray latest_output_;
  ros::Time last_received_at_;
  bool has_received_ = false;
  int last_logged_valid_ = -1;
};

}  // namespace perception_pointcloud

int main(int argc, char** argv)
{
  ros::init(argc, argv, "perception_pointcloud");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");
  try
  {
    perception_pointcloud::PointcloudNode node(nh, pnh);
    ros::AsyncSpinner spinner(2);
    spinner.start();
    ros::waitForShutdown();
  }
  catch (const std::exception& exception)
  {
    ROS_FATAL("pointcloud: initialization failed: %s", exception.what());
    return 1;
  }
  return 0;
}
