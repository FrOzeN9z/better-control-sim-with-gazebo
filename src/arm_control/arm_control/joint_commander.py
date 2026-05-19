"""
关节指令节点 — 直接关节空间控制 (Action 接口)
用于上位机 slider 控制单个关节
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory


class JointCommander(Node):
    """直接控制单个或所有关节角度"""

    JOINT_NAMES = ['joint1', 'joint2', 'joint3',
                   'joint4', 'joint5', 'joint6']

    def __init__(self):
        super().__init__('joint_commander')
        self._action = ActionClient(self, FollowJointTrajectory,
                                     '/joint_trajectory_controller/follow_joint_trajectory')
        self.get_logger().info('JointCommander ready')

    def _wait_for_server(self):
        if self._action.server_is_ready():
            return True
        self.get_logger().info('Waiting for action server...')
        return self._action.wait_for_server(timeout_sec=5.0)

    def send_joint_target(self, positions, duration=1.0):
        """发送关节目标

        Args:
            positions: 6 个关节角度 (rad)
            duration: 运动时间 (s)
        """
        traj = JointTrajectory()
        traj.joint_names = self.JOINT_NAMES

        pt = JointTrajectoryPoint()
        pt.positions = [float(p) for p in positions]
        pt.time_from_start.sec = int(duration)
        pt.time_from_start.nanosec = int((duration % 1) * 1e9)
        traj.points.append(pt)

        if not self._wait_for_server():
            self.get_logger().error('Action server not available')
            return

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        self._action.send_goal_async(goal)
        self.get_logger().info(
            f'Joint target: {[f"{np.degrees(p):.1f}°" for p in positions]}')

    def send_joint_target_single(self, joint_idx, angle_rad, duration=1.0):
        """发送单个关节目标 (保持其他关节当前位置)

        Args:
            joint_idx: 关节索引 0-5
            angle_rad: 目标角度 (rad)
            duration: 运动时间 (s)
        """
        positions = [0.0] * 6
        positions[joint_idx] = float(angle_rad)
        self.get_logger().info(
            f'Joint {joint_idx + 1} → {np.degrees(angle_rad):.1f}°')
        self.send_joint_target(positions, duration)

    def interactive(self):
        """交互式命令行"""
        print()
        print('=' * 50)
        print('  JointCommander — 关节空间控制')
        print('  命令:')
        print('    j <angles>   设置 6 关节角 (deg)')
        print('    j1 <deg>     设置单个关节')
        print('    home         回零位')
        print('    q / quit     退出')
        print('  示例: j 0 30 -45 0 0 0')
        print('=' * 50)
        print()

        while rclpy.ok():
            try:
                cmd = input('joint> ').strip()
                if not cmd:
                    continue
                parts = cmd.split()
                op = parts[0].lower()

                if op in ('q', 'quit', 'exit'):
                    break
                elif op == 'home':
                    self.send_joint_target([0.0] * 6, duration=2.0)
                elif op == 'j':
                    angles_deg = list(map(float, parts[1:7]))
                    angles_rad = [np.radians(a) for a in angles_deg]
                    self.send_joint_target(angles_rad)
                elif op.startswith('j') and len(op) == 2 and op[1].isdigit():
                    idx = int(op[1]) - 1
                    deg = float(parts[1])
                    self.send_joint_target_single(idx, np.radians(deg))
                else:
                    print(f'Unknown: {op}')
                    print('Available: j, j1-j6, home, quit')
            except (ValueError, IndexError) as e:
                print(f'Error: {e}')
            except KeyboardInterrupt:
                break


def main():
    rclpy.init()
    node = JointCommander()
    try:
        node.interactive()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
