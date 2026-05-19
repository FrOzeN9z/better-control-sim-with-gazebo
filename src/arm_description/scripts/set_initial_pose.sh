#!/bin/bash
# Set initial "上凸" pose after controllers are loaded.
# q = [0.0, 0.8, -0.8, 0.0, -0.3, 0.0] rad
# J2≈46°上抬, J3≈-46°后弯, J5≈-17°腕调

sleep 2  # give controller spawner time to finish

ros2 action send_goal \
  /joint_trajectory_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [joint1, joint2, joint3, joint4, joint5, joint6],
   points: [{positions: [0.0, 0.8, -0.8, 0.0, -0.3, 0.0],
             time_from_start: {sec: 2, nanosec: 0}}]}}" \
  -t 10 2>&1
