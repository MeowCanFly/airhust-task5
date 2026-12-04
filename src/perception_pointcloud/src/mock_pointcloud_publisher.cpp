#include <geometry_msgs/PoseStamped.h>
#include <livox_ros_driver2/CustomMsg.h>
#include <livox_ros_driver2/CustomPoint.h>
#include <pcl/common/transforms.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <ros/ros.h>

#include <Eigen/Geometry>

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

using Cloud = pcl::PointCloud<pcl::PointXYZI>;

void addCylinder(Cloud& cloud, double x, double y)
{
  for (int angle_index = 0; angle_index < 24; ++angle_index)
  {
    const double angle = 6.283185307179586 * angle_index / 24.0;
    for (int level = 0; level < 16; ++level)
    {
      pcl::PointXYZI point;
      point.x = x + 0.1 * std::cos(angle);
      point.y = y + 0.1 * std::sin(angle);
      point.z = 0.04 + (1.5 - 0.04) * level / 15.0;
      point.intensity = 50.0;
      cloud.push_back(point);
    }
  }
}

void addNearArc(Cloud& cloud)
{
  for (int index = 0; index < 32; ++index)
  {
    const double angle = -0.55 + 1.10 * index / 31.0;
    for (int level = 0; level < 5; ++level)
    {
      pcl::PointXYZI point;
      point.x = 0.6 + 0.1 * std::cos(angle);
      point.y = 0.1 * std::sin(angle);
      point.z = 1.23 + 0.035 * level;
      point.intensity = 50.0;
      cloud.push_back(point);
    }
  }
}

}  // namespace

int main(int argc, char** argv)
{
  ros::init(argc, argv, "mock_pointcloud");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  const std::string scenario = pnh.param<std::string>("scenario", "normal");
  if (scenario != "normal" && scenario != "empty" &&
      scenario != "invalid" && scenario != "stopped" &&
      scenario != "near_arc" && scenario != "bad_frame" &&
      scenario != "malformed" && scenario != "pose_stopped")
  {
    ROS_FATAL("Unknown mock scenario: %s", scenario.c_str());
    return 1;
  }
  const int stop_after_scans = pnh.param("stop_after_scans", 10);
  const double publish_rate = pnh.param("publish_rate", 10.0);
  const double yaw = pnh.param("yaw", 0.3);
  const std::string map_frame = pnh.param<std::string>("map_frame", "map");

  std::vector<double> sensor_xyz;
  std::vector<double> sensor_rpy;
  pnh.param("sensor_xyz", sensor_xyz, std::vector<double>{-0.025, 0.0, 0.13});
  pnh.param("sensor_rpy", sensor_rpy, std::vector<double>{0.0, 0.0, 0.0});
  if (sensor_xyz.size() != 3 || sensor_rpy.size() != 3 || publish_rate <= 0.0)
  {
    ROS_FATAL("Invalid mock extrinsic or publish rate");
    return 1;
  }

  geometry_msgs::PoseStamped pose;
  pose.header.frame_id = map_frame;
  pose.pose.position.z = 1.2;
  pose.pose.orientation.z = std::sin(yaw / 2.0);
  pose.pose.orientation.w = std::cos(yaw / 2.0);

  Eigen::Affine3d map_from_sensor = Eigen::Affine3d::Identity();
  map_from_sensor.translate(Eigen::Vector3d(0.0, 0.0, 1.2));
  map_from_sensor.rotate(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
  map_from_sensor.translate(Eigen::Vector3d(
      sensor_xyz[0], sensor_xyz[1], sensor_xyz[2]));
  map_from_sensor.rotate(Eigen::AngleAxisd(sensor_rpy[2], Eigen::Vector3d::UnitZ()));
  map_from_sensor.rotate(Eigen::AngleAxisd(sensor_rpy[1], Eigen::Vector3d::UnitY()));
  map_from_sensor.rotate(Eigen::AngleAxisd(sensor_rpy[0], Eigen::Vector3d::UnitX()));

  Cloud map_cloud;
  for (int x_index = 0; x_index <= 15; ++x_index)
  {
    for (int y_index = 0; y_index <= 14; ++y_index)
    {
      pcl::PointXYZI ground;
      ground.x = 0.5 + 0.4 * x_index;
      ground.y = -1.8 + 0.4 * y_index;
      ground.z = 0.0;
      ground.intensity = 10.0;
      map_cloud.push_back(ground);
    }
  }
  addCylinder(map_cloud, 2.0, 0.0);
  addCylinder(map_cloud, 4.0, 1.0);
  for (int y_index = 0; y_index < 20; ++y_index)
  {
    for (int z_index = 0; z_index < 12; ++z_index)
    {
      pcl::PointXYZI wall;
      wall.x = 6.8;
      wall.y = -1.5 + 4.0 * y_index / 19.0;
      wall.z = 2.0 * z_index / 11.0;
      wall.intensity = 50.0;
      map_cloud.push_back(wall);
    }
  }

  Cloud normal_cloud;
  pcl::transformPointCloud(map_cloud, normal_cloud, map_from_sensor.inverse().cast<float>());
  Cloud near_arc_cloud;
  {
    Cloud near_arc_map;
    addNearArc(near_arc_map);
    pcl::transformPointCloud(
        near_arc_map, near_arc_cloud, map_from_sensor.inverse().cast<float>());
  }
  const float nan = std::numeric_limits<float>::quiet_NaN();
  pcl::PointXYZI invalid_point;
  invalid_point.x = invalid_point.y = invalid_point.z = nan;
  invalid_point.intensity = 0.0;
  normal_cloud.push_back(invalid_point);

  const std::string cloud_topic = pnh.param<std::string>("cloud_topic", "/livox/lidar");
  const std::string pose_topic =
      pnh.param<std::string>("pose_topic", "/mavros/local_position/pose");
  ros::Publisher cloud_publisher = nh.advertise<livox_ros_driver2::CustomMsg>(cloud_topic, 1);
  ros::Publisher pose_publisher = nh.advertise<geometry_msgs::PoseStamped>(pose_topic, 1);

  ros::Rate rate(publish_rate);
  int scan_count = 0;
  while (ros::ok())
  {
    const ros::Time stamp = ros::Time::now();
    pose.header.stamp = stamp;
    if (scenario != "pose_stopped" || scan_count < stop_after_scans)
      pose_publisher.publish(pose);

    if (scenario != "stopped" || scan_count < stop_after_scans)
    {
      Cloud cloud;
      if (scenario == "normal" || scenario == "stopped" ||
          scenario == "pose_stopped")
        cloud = normal_cloud;
      else if (scenario == "near_arc")
        cloud = near_arc_cloud;
      else if (scenario == "bad_frame" || scenario == "malformed")
        cloud = normal_cloud;
      else if (scenario == "invalid")
      {
        cloud.points.assign(12, invalid_point);
        cloud.width = 12;
        cloud.height = 1;
        cloud.is_dense = false;
      }

      livox_ros_driver2::CustomMsg message;
      message.header.stamp = stamp;
      message.header.frame_id = scenario == "bad_frame" ? "bad_frame" : "laser_livox";
      message.lidar_id = 0;
      message.point_num =
          scenario == "malformed" ? cloud.size() + 1 : cloud.size();
      message.points.reserve(cloud.size());
      for (std::size_t index = 0; index < cloud.size(); ++index)
      {
        livox_ros_driver2::CustomPoint point;
        point.offset_time = index * 100;
        point.x = cloud[index].x;
        point.y = cloud[index].y;
        point.z = cloud[index].z;
        point.reflectivity = static_cast<std::uint8_t>(cloud[index].intensity);
        point.tag = 0;
        point.line = 0;
        message.points.push_back(point);
      }
      cloud_publisher.publish(message);
      ++scan_count;
    }
    ros::spinOnce();
    rate.sleep();
  }
  return 0;
}
