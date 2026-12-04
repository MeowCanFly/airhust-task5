#include <gtest/gtest.h>
#include <mission_msgs/ObstacleArray.h>
#include <ros/ros.h>

#include <mutex>

namespace
{

class MockNearArcTest : public testing::Test
{
protected:
  void SetUp() override
  {
    subscriber_ = nh_.subscribe(
        "/pointcloud/obstacles", 10, &MockNearArcTest::callback, this);
    spinner_.start();
  }

  void TearDown() override
  {
    spinner_.stop();
    subscriber_.shutdown();
  }

  void callback(const mission_msgs::ObstacleArray::ConstPtr& msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_ = *msg;
    has_latest_ = true;
  }

  bool waitForSingleObstacle()
  {
    const ros::WallTime deadline = ros::WallTime::now() + ros::WallDuration(8.0);
    while (ros::ok() && ros::WallTime::now() < deadline)
    {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (has_latest_ && latest_.valid && latest_.obstacles.size() == 1)
          return true;
      }
      ros::WallDuration(0.02).sleep();
    }
    return false;
  }

  mission_msgs::ObstacleArray latest()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return latest_;
  }

  ros::NodeHandle nh_;
  ros::Subscriber subscriber_;
  ros::AsyncSpinner spinner_{1};
  std::mutex mutex_;
  mission_msgs::ObstacleArray latest_;
  bool has_latest_ = false;
};

TEST_F(MockNearArcTest, PublishesSingleNearPillar)
{
  ASSERT_TRUE(waitForSingleObstacle());
  const mission_msgs::ObstacleArray output = latest();
  EXPECT_EQ("map", output.header.frame_id);
  EXPECT_NEAR(0.6, output.obstacles[0].center.x, 0.05);
  EXPECT_NEAR(0.0, output.obstacles[0].center.y, 0.05);
  EXPECT_NEAR(0.1, output.obstacles[0].radius, 0.03);
  EXPECT_NEAR(1.37, output.obstacles[0].height, 0.08);
}

}  // namespace

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  ros::init(argc, argv, "mock_near_arc_test");
  const int result = RUN_ALL_TESTS();
  ros::shutdown();
  return result;
}
