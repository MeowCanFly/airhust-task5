#include <geometry_msgs/PoseStamped.h>
#include <gtest/gtest.h>
#include <livox_ros_driver2/CustomMsg.h>
#include <livox_ros_driver2/CustomPoint.h>
#include <mission_msgs/ObstacleArray.h>
#include <ros/ros.h>

#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <mutex>
#include <vector>

namespace
{

using Cloud = std::vector<std::array<double, 3>>;

void addCylinder(Cloud& cloud, double x, double y)
{
  for (int angle_index = 0; angle_index < 32; ++angle_index)
  {
    const double angle = 6.283185307179586 * angle_index / 32.0;
    for (int level = 0; level < 20; ++level)
    {
      cloud.push_back({x + 0.1 * std::cos(angle),
                       y + 0.1 * std::sin(angle),
                       0.02 + 1.48 * level / 19.0});
    }
  }
}

class PointcloudSemanticsTest : public testing::Test
{
protected:
  void SetUp() override
  {
    cloud_publisher_ = nh_.advertise<livox_ros_driver2::CustomMsg>("/livox/lidar", 1);
    pose_publisher_ =
        nh_.advertise<geometry_msgs::PoseStamped>("/mavros/local_position/pose", 1);
    obstacle_subscriber_ = nh_.subscribe(
        "/pointcloud/obstacles", 10, &PointcloudSemanticsTest::obstacleCallback, this);
    spinner_.start();
  }

  void TearDown() override
  {
    pose_timer_.stop();
    spinner_.stop();
    cloud_publisher_.shutdown();
    pose_publisher_.shutdown();
    obstacle_subscriber_.shutdown();
  }

  void obstacleCallback(const mission_msgs::ObstacleArray::ConstPtr& msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_ = *msg;
    has_latest_ = true;
  }

  bool waitFor(const std::function<bool(const mission_msgs::ObstacleArray&)>& predicate,
               double timeout = 4.0)
  {
    const ros::WallTime deadline = ros::WallTime::now() + ros::WallDuration(timeout);
    while (ros::ok() && ros::WallTime::now() < deadline)
    {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (has_latest_ && predicate(latest_))
          return true;
      }
      ros::WallDuration(0.02).sleep();
    }
    return false;
  }

  bool waitForConnections()
  {
    const ros::WallTime deadline = ros::WallTime::now() + ros::WallDuration(4.0);
    while (ros::ok() && ros::WallTime::now() < deadline)
    {
      if (cloud_publisher_.getNumSubscribers() > 0 &&
          pose_publisher_.getNumSubscribers() > 0)
        return true;
      ros::WallDuration(0.02).sleep();
    }
    return false;
  }

  void startPoseStream()
  {
    pose_timer_ = nh_.createTimer(
        ros::Duration(0.05), &PointcloudSemanticsTest::publishPose, this);
  }

  void publishPose(const ros::TimerEvent&)
  {
    geometry_msgs::PoseStamped pose;
    pose.header.stamp = ros::Time::now();
    pose.header.frame_id = "map";
    pose.pose.orientation.w = 1.0;
    pose_publisher_.publish(pose);
  }

  ros::Time publishCloud(const Cloud& cloud,
                         const std::string& frame_id = "laser_livox",
                         int point_count_delta = 0)
  {
    const ros::Time stamp = ros::Time::now();
    livox_ros_driver2::CustomMsg msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = frame_id;
    msg.point_num = cloud.size() + point_count_delta;
    msg.points.reserve(cloud.size());
    for (std::size_t index = 0; index < cloud.size(); ++index)
    {
      livox_ros_driver2::CustomPoint point;
      point.offset_time = index * 100;
      point.x = cloud[index][0];
      point.y = cloud[index][1];
      point.z = cloud[index][2];
      point.reflectivity = 50;
      msg.points.push_back(point);
    }
    cloud_publisher_.publish(msg);
    return stamp;
  }

  mission_msgs::ObstacleArray latest()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return latest_;
  }

  ros::NodeHandle nh_;
  ros::Publisher cloud_publisher_;
  ros::Publisher pose_publisher_;
  ros::Subscriber obstacle_subscriber_;
  ros::Timer pose_timer_;
  ros::AsyncSpinner spinner_{1};
  std::mutex mutex_;
  mission_msgs::ObstacleArray latest_;
  bool has_latest_ = false;
};

TEST_F(PointcloudSemanticsTest, NormalEmptyInvalidTimeoutAndRecovery)
{
  ASSERT_TRUE(waitFor([](const mission_msgs::ObstacleArray& msg)
                      { return !msg.valid && msg.obstacles.empty(); }));
  ASSERT_TRUE(waitForConnections());
  startPoseStream();
  publishPose(ros::TimerEvent());
  ros::WallDuration(0.15).sleep();

  Cloud normal;
  addCylinder(normal, 2.0, 0.0);
  addCylinder(normal, 4.0, 1.0);
  ros::Time stamp = publishCloud(normal);
  ASSERT_TRUE(waitFor([stamp](const mission_msgs::ObstacleArray& msg)
                      { return msg.valid && msg.header.stamp == stamp; }));
  mission_msgs::ObstacleArray output = latest();
  EXPECT_EQ("map", output.header.frame_id);
  ASSERT_EQ(2u, output.obstacles.size());
  EXPECT_NEAR(2.0, output.obstacles[0].center.x, 0.04);
  EXPECT_NEAR(0.0, output.obstacles[0].center.y, 0.04);
  EXPECT_NEAR(4.0, output.obstacles[1].center.x, 0.04);
  EXPECT_NEAR(1.0, output.obstacles[1].center.y, 0.04);
  EXPECT_NEAR(0.1, output.obstacles[0].radius, 0.03);
  EXPECT_NEAR(1.5, output.obstacles[0].height, 0.12);

  stamp = publishCloud(Cloud());
  ASSERT_TRUE(waitFor([stamp](const mission_msgs::ObstacleArray& msg)
                      {
                        return msg.valid && msg.obstacles.empty() &&
                               msg.header.stamp == stamp;
                      }));

  const double nan = std::numeric_limits<double>::quiet_NaN();
  Cloud invalid(12, {nan, nan, nan});
  stamp = publishCloud(invalid);
  ASSERT_TRUE(waitFor([stamp](const mission_msgs::ObstacleArray& msg)
                      {
                        return !msg.valid && msg.obstacles.empty() &&
                               msg.header.stamp == stamp;
                      }));

  stamp = publishCloud(normal);
  ASSERT_TRUE(waitFor([stamp](const mission_msgs::ObstacleArray& msg)
                      { return msg.valid && msg.header.stamp == stamp; }));

  ros::WallDuration(0.20).sleep();
  stamp = publishCloud(normal, "bad_frame");
  ASSERT_TRUE(waitFor([stamp](const mission_msgs::ObstacleArray& msg)
                      {
                        return !msg.valid && msg.obstacles.empty() &&
                               msg.header.stamp == stamp;
                      }));

  stamp = publishCloud(normal, "laser_livox", 1);
  ASSERT_TRUE(waitFor([stamp](const mission_msgs::ObstacleArray& msg)
                      {
                        return !msg.valid && msg.obstacles.empty() &&
                               msg.header.stamp == stamp;
                      }));

  stamp = publishCloud(normal);
  ASSERT_TRUE(waitFor([stamp](const mission_msgs::ObstacleArray& msg)
                      { return msg.valid && msg.header.stamp == stamp; }));

  ros::WallDuration(0.20).sleep();
  // Stop only the pose stream. A fresh cloud must still fail closed until a
  // new map pose arrives, then the next scan recovers normally.
  pose_timer_.stop();
  ros::WallDuration(0.65).sleep();
  stamp = publishCloud(normal);
  ASSERT_TRUE(waitFor([stamp](const mission_msgs::ObstacleArray& msg)
                      {
                        return !msg.valid && msg.obstacles.empty() &&
                               msg.header.stamp == stamp;
                      }));
  startPoseStream();
  publishPose(ros::TimerEvent());
  ros::WallDuration(0.05).sleep();
  stamp = publishCloud(normal);
  ASSERT_TRUE(waitFor([stamp](const mission_msgs::ObstacleArray& msg)
                      { return msg.valid && msg.header.stamp == stamp; }));

  // Stop the cloud stream while pose continues. Timeout output must use the
  // current time so downstream does not mistake repeated old data for a scan.
  ASSERT_TRUE(waitFor([stamp](const mission_msgs::ObstacleArray& msg)
                      {
                        return !msg.valid && msg.obstacles.empty() &&
                               msg.header.stamp > stamp;
                      }));

  stamp = publishCloud(normal);
  ASSERT_TRUE(waitFor([stamp](const mission_msgs::ObstacleArray& msg)
                      { return msg.valid && msg.header.stamp == stamp; }));
}

}  // namespace

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  ros::init(argc, argv, "pointcloud_node_test");
  const int result = RUN_ALL_TESTS();
  ros::shutdown();
  return result;
}
