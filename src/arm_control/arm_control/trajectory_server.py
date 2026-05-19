"""
轨迹服务器 — 笛卡尔目标 → IK → joint_trajectory_controller (Action 接口)
"""
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory
import numpy as np

from .kinematics import inverse_kinematics, interpolate_linear, end_effector_xyz


JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']


class TrajectoryServer(Node):
    """接收 Cartesian 目标，通过 Action 接口控制机械臂"""

    def __init__(self):
        super().__init__('trajectory_server')
        self._action = ActionClient(self, FollowJointTrajectory,
                                     '/joint_trajectory_controller/follow_joint_trajectory')
        self.joint_names = JOINTS
        self._current_q = np.zeros(6)
        self.get_logger().info('TrajectoryServer ready')

    def _wait_for_server(self):
        if not self._action.server_is_ready():
            self.get_logger().info('Waiting for action server...')
            if not self._action.wait_for_server(timeout_sec=5.0):
                self.get_logger().error('Action server not available')
                return False
        return True

    def set_joints(self, q, duration=1.0):
        """直接设 6 关节角"""
        q = [float(p) for p in q]

        traj = JointTrajectory()
        traj.joint_names = JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = q
        pt.time_from_start.sec = int(duration)
        pt.time_from_start.nanosec = int((duration % 1) * 1e9)
        traj.points.append(pt)

        if not self._wait_for_server():
            return False

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        self._action.send_goal_async(goal)
        self._current_q = np.array(q)
        self.get_logger().info(f'Joints set: {[f"{a:.2f}" for a in q]}')
        return True

    def send_trajectory(self, q_waypoints, duration_per_pt=0.05):
        """发送多点轨迹"""
        traj = JointTrajectory()
        traj.joint_names = JOINTS
        t = 0.0
        for q in q_waypoints:
            pt = JointTrajectoryPoint()
            pt.positions = [float(p) for p in q]
            pt.time_from_start.sec = int(t)
            pt.time_from_start.nanosec = int((t % 1) * 1e9)
            traj.points.append(pt)
            t += duration_per_pt

        if not self._wait_for_server():
            return False

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        self._action.send_goal_async(goal)
        self._current_q = np.array(q_waypoints[-1])
        return True

    def move_to(self, target_xyz, step_mm=2.0):
        target_xyz = np.array(target_xyz, dtype=float)
        q_target = inverse_kinematics(target_xyz, seed=self._current_q.copy())
        if q_target is None:
            self.get_logger().error(f'IK failed for {target_xyz}')
            return False

        current_xyz = end_effector_xyz(self._current_q)
        waypoints = interpolate_linear(current_xyz, target_xyz, step=step_mm)

        q_waypoints = []
        seed = self._current_q.copy()
        for wp in waypoints:
            q = inverse_kinematics(wp, seed=seed)
            if q is not None:
                q_waypoints.append(q.tolist())
                seed = q

        if not q_waypoints:
            return False

        ok = self.send_trajectory(q_waypoints)
        if ok:
            self.get_logger().info(f'Move to {tuple(target_xyz)}: {len(q_waypoints)} pts')
        return ok

    def draw_circle(self, center, radius, normal=(0, 0, 1), step_deg=3.0):
        center = np.array(center, dtype=float)
        normal = np.array(normal, dtype=float)
        normal = normal / np.linalg.norm(normal)
        radius = float(radius)

        if abs(normal[2]) < 0.9:
            u = np.cross(normal, [0, 0, 1])
        else:
            u = np.cross(normal, [1, 0, 0])
        u = u / np.linalg.norm(u)
        v = np.cross(normal, u)

        waypoints = []
        for i in range(int(360 / step_deg) + 1):
            angle = np.radians(i * step_deg)
            waypoints.append(center + radius * (np.cos(angle) * u + np.sin(angle) * v))

        return self._execute_waypoints(waypoints)

    def draw_square(self, p1, p2, step_mm=2.0):
        p1, p2 = np.array(p1, dtype=float), np.array(p2, dtype=float)
        corners = [p1, [p2[0], p1[1], p1[2]], p2, [p1[0], p2[1], p2[2]], p1]
        waypoints = []
        for i in range(len(corners) - 1):
            waypoints.extend(interpolate_linear(corners[i], corners[i + 1], step=step_mm))
        return self._execute_waypoints(waypoints)

    def _execute_waypoints(self, waypoints):
        q_waypoints = []
        seed = self._current_q.copy()
        for wp in waypoints:
            q = inverse_kinematics(wp, seed=seed)
            if q is not None:
                q_waypoints.append(q.tolist())
                seed = q
        if q_waypoints:
            return self.send_trajectory(q_waypoints)
        return False


def main():
    rclpy.init()
    node = TrajectoryServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
