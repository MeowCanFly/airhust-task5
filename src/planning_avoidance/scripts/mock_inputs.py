#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""开发用 mock 输入：没有 mission_control / perception_pointcloud 时独立调避障。

按 docs/interfaces.md §9 实现完整消息语义，覆盖四类测试情况：
  ~mode:=normal   valid=true + 柱子列表（正常数据）
  ~mode:=empty    valid=true + 空列表（正常但无柱子）
  ~mode:=invalid  valid=false（内容必须被下游忽略；故意带假柱子验证）
  ~mode:=stop     前 ~stop_after 秒正常发布，之后完全停止（输入停止/超时）

发布（全部是契约登记的 topic，不新增接口）：
  /pointcloud/obstacles   mission_msgs/ObstacleArray   ~rate Hz（默认 10）
  /mission/goal           geometry_msgs/PoseStamped    latch
  /mission/state          std_msgs/String              latch + 1 Hz 重复
  /mavros/local_position/pose  仅 ~publish_pose:=true（真 mavros 在跑时必须 false）

用法示例：
  rosrun planning_avoidance mock_inputs.py _mode:=normal
  roslaunch planning_avoidance avoidance.launch
  # 观察 CROSS_OBSTACLES 下 valid=false / 停发 → 节点应立即安全悬停

坐标一律 MAVROS map 系（原点 H）。默认柱子在避障区，目标在过渡区 (7, 0, 1.2)。
"""

import math

import rospy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String

from mission_msgs.msg import Obstacle, ObstacleArray


def _parse_pillars(text):
    pillars = []
    for chunk in str(text).split(";"):
        chunk = chunk.strip()
        if not chunk:
            continue
        parts = chunk.split(",")
        if len(parts) != 2:
            rospy.logwarn("忽略无法解析的柱子坐标: %s", chunk)
            continue
        pillars.append((float(parts[0]), float(parts[1])))
    return pillars


def _pose_stamped(x, y, z, yaw=0.0):
    msg = PoseStamped()
    msg.header.stamp = rospy.Time.now()
    msg.header.frame_id = "map"
    msg.pose.position.x = x
    msg.pose.position.y = y
    msg.pose.position.z = z
    msg.pose.orientation.z = math.sin(yaw / 2.0)
    msg.pose.orientation.w = math.cos(yaw / 2.0)
    return msg


def main():
    rospy.init_node("planning_avoidance_mock")
    mode = str(rospy.get_param("~mode", "normal")).lower()
    if mode not in ("normal", "empty", "invalid", "stop"):
        rospy.logwarn("未知 ~mode=%s，回退 normal", mode)
        mode = "normal"
    pillars = _parse_pillars(rospy.get_param(
        "~pillars", "2.0,0.5;2.6,-0.4;3.4,0.8"))
    goal = (float(rospy.get_param("~goal_x", 7.0)),
            float(rospy.get_param("~goal_y", 0.0)),
            float(rospy.get_param("~goal_z", 1.2)))
    mission_state = str(rospy.get_param("~mission_state", "CROSS_OBSTACLES"))
    publish_pose = bool(rospy.get_param("~publish_pose", False))
    pose_xyz = (float(rospy.get_param("~pose_x", 0.0)),
                float(rospy.get_param("~pose_y", 0.0)),
                float(rospy.get_param("~pose_z", 1.2)))
    rate = float(rospy.get_param("~rate", 10.0))
    stop_after = float(rospy.get_param("~stop_after", 5.0))

    obstacle_pub = rospy.Publisher("/pointcloud/obstacles", ObstacleArray,
                                   queue_size=1)
    goal_pub = rospy.Publisher("/mission/goal", PoseStamped, queue_size=1,
                               latch=True)
    state_pub = rospy.Publisher("/mission/state", String, queue_size=1,
                                latch=True)
    pose_pub = None
    if publish_pose:
        pose_pub = rospy.Publisher("/mavros/local_position/pose", PoseStamped,
                                   queue_size=1)

    goal_pub.publish(_pose_stamped(goal[0], goal[1], goal[2]))
    state_pub.publish(String(data=mission_state))
    rospy.loginfo("mock[%s]: %d 根柱子, 目标 (%.2f, %.2f, %.2f), 状态 %s, pose=%s",
                  mode, len(pillars), goal[0], goal[1], goal[2],
                  mission_state, publish_pose)

    start = rospy.Time.now()
    last_state = rospy.Time(0)
    stopped_announced = False
    rate_obj = rospy.Rate(rate)
    while not rospy.is_shutdown():
        now = rospy.Time.now()

        # 状态按契约 1 Hz 重复（latch 已发首帧）
        if (now - last_state).to_sec() >= 1.0:
            state_pub.publish(String(data=mission_state))
            last_state = now

        elapsed = (now - start).to_sec()
        publishing = not (mode == "stop" and elapsed > stop_after)
        if mode == "stop" and not publishing and not stopped_announced:
            rospy.loginfo("mock[stop]: 已停止发布障碍数据（测试下游超时悬停）")
            stopped_announced = True

        if publishing:
            arr = ObstacleArray()
            arr.header.stamp = now
            arr.header.frame_id = "map"
            if mode == "invalid":
                arr.valid = False
                # 故意带内容：契约要求 valid=false 时下游必须忽略
                source = pillars if pillars else [(2.0, 0.0)]
            elif mode == "empty":
                arr.valid = True
                source = []
            else:
                arr.valid = True
                source = pillars
            for (x, y) in source:
                ob = Obstacle()
                ob.center.x = x
                ob.center.y = y
                ob.center.z = 0.0
                ob.radius = 0.1
                ob.height = 1.5
                arr.obstacles.append(ob)
            obstacle_pub.publish(arr)

        if pose_pub is not None:
            pose_pub.publish(_pose_stamped(pose_xyz[0], pose_xyz[1],
                                           pose_xyz[2]))

        rate_obj.sleep()


if __name__ == "__main__":
    main()