"""
上位机控制界面 — PySide6 + ROS2
支持: 笛卡尔坐标控制, 关节空间控制, 图形绘制(圆/方形)
"""
import sys
import threading
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState

from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QPushButton, QLabel, QLineEdit, QDoubleSpinBox, QGroupBox,
    QGridLayout, QTextEdit, QTabWidget, QSlider, QSpinBox,
)
from PySide6.QtCore import Qt, QTimer, Signal, Slot

from arm_control.kinematics import (
    inverse_kinematics, interpolate_linear, end_effector_xyz,
)

JOINT_NAMES = ['joint1', 'joint2', 'joint3',
               'joint4', 'joint5', 'joint6']


class ROS2Bridge(Node):
    """ROS2 通信桥接 — 运行在独立线程"""

    joint_state_signal = Signal(list)  # 6 个关节角 (rad)

    def __init__(self):
        super().__init__('arm_gui_bridge')

        self._action = ActionClient(self, FollowJointTrajectory,
                                     '/joint_trajectory_controller/follow_joint_trajectory')

        self.create_subscription(
            JointState,
            '/joint_states',
            self._joint_state_cb,
            10,
        )

        self._current_joints = [0.0] * 6
        self.get_logger().info('GUI ROS2 bridge ready')

    def _wait_for_server(self):
        if self._action.server_is_ready():
            return True
        self.get_logger().info('Waiting for action server...')
        return self._action.wait_for_server(timeout_sec=5.0)

    def _joint_state_cb(self, msg):
        positions = []
        for name in JOINT_NAMES:
            if name in msg.name:
                idx = msg.name.index(name)
                positions.append(float(msg.position[idx]))
            else:
                positions.append(0.0)
        self._current_joints = positions
        self.joint_state_signal.emit(positions)

    def send_joint_target(self, positions_rad, duration=1.0):
        traj = JointTrajectory()
        traj.joint_names = JOINT_NAMES

        pt = JointTrajectoryPoint()
        pt.positions = [float(p) for p in positions_rad]
        pt.time_from_start.sec = int(duration)
        pt.time_from_start.nanosec = int((duration % 1) * 1e9)
        traj.points.append(pt)

        if not self._wait_for_server():
            return

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        self._action.send_goal_async(goal)

    def send_trajectory(self, positions_list, duration_per_pt=0.05):
        """发送多点轨迹"""
        traj = JointTrajectory()
        traj.joint_names = JOINT_NAMES
        t = 0.0
        for pos in positions_list:
            pt = JointTrajectoryPoint()
            pt.positions = [float(p) for p in pos]
            pt.time_from_start.sec = int(t)
            pt.time_from_start.nanosec = int((t % 1) * 1e9)
            traj.points.append(pt)
            t += duration_per_pt

        if not self._wait_for_server():
            return

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        self._action.send_goal_async(goal)


class ArmGUI(QMainWindow):
    """上位机主窗口"""

    def __init__(self):
        super().__init__()
        self.setWindowTitle('六轴机械臂上位机 — Gazebo 控制')
        self.setMinimumSize(800, 600)

        # ROS2 bridge (created in ROS thread)
        self._bridge = None
        self._joint_angles = [0.0] * 6

        self._setup_ui()

    def _setup_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        layout = QVBoxLayout(central)

        # Tab widget
        tabs = QTabWidget()
        layout.addWidget(tabs)

        tabs.addTab(self._create_cartesian_tab(), '笛卡尔空间')
        tabs.addTab(self._create_joint_tab(), '关节空间')
        tabs.addTab(self._create_shape_tab(), '图形绘制')
        tabs.addTab(self._create_status_tab(), '状态')

    def _create_cartesian_tab(self):
        w = QWidget()
        layout = QVBoxLayout(w)

        # Coordinate inputs
        grp = QGroupBox('末端坐标 (mm)')
        grid = QGridLayout()
        self._cart_inputs = []
        for i, label in enumerate(['X:', 'Y:', 'Z:']):
            grid.addWidget(QLabel(label), i, 0)
            sb = QDoubleSpinBox()
            sb.setRange(-500, 500)
            sb.setDecimals(1)
            sb.setValue(240 if i == 0 else (-40 if i == 1 else 0))
            grid.addWidget(sb, i, 1)
            self._cart_inputs.append(sb)
        grp.setLayout(grid)
        layout.addWidget(grp)

        # Move button
        btn_move = QPushButton('移动到目标')
        btn_move.clicked.connect(self._on_move_to)
        layout.addWidget(btn_move)

        # Quick positions
        grp2 = QGroupBox('快速定位')
        grid2 = QGridLayout()
        quick = [
            ('零点 (240, -40, -135)', (240, -40, -135)),
            ('上方 (200, 0, 200)', (200, 0, 200)),
            ('画板中心 (200, 0, 50)', (200, 0, 50)),
        ]
        for i, (label, pos) in enumerate(quick):
            btn = QPushButton(label)
            btn.clicked.connect(lambda checked, p=pos: self._quick_move(p))
            grid2.addWidget(btn, i // 2, i % 2)
        grp2.setLayout(grid2)
        layout.addWidget(grp2)

        layout.addStretch()
        return w

    def _create_joint_tab(self):
        w = QWidget()
        layout = QVBoxLayout(w)

        self._joint_sliders = []
        self._joint_labels = []
        limits_deg = [(-180, 180), (-90, 90), (-90, 45),
                      (-180, 180), (-120, 120), (-180, 180)]

        for i in range(6):
            grp = QGroupBox(f'J{i+1}')
            hbox = QHBoxLayout()

            slider = QSlider(Qt.Horizontal)
            slider.setRange(limits_deg[i][0] * 10, limits_deg[i][1] * 10)
            slider.setValue(0)
            slider.valueChanged.connect(
                lambda v, idx=i: self._on_joint_slider(idx, v / 10.0))
            hbox.addWidget(slider)
            self._joint_sliders.append(slider)

            label = QLabel('0.0°')
            label.setMinimumWidth(60)
            hbox.addWidget(label)
            self._joint_labels.append(label)

            grp.setLayout(hbox)
            layout.addWidget(grp)

        btn_home = QPushButton('复位到零点')
        btn_home.clicked.connect(self._on_home)
        layout.addWidget(btn_home)

        layout.addStretch()
        return w

    def _create_shape_tab(self):
        w = QWidget()
        layout = QVBoxLayout(w)

        # Circle
        grp1 = QGroupBox('画圆')
        g1 = QGridLayout()
        fields_c = [('圆心 X:', 200.0), ('圆心 Y:', 0.0),
                    ('圆心 Z:', 50.0), ('半径 R:', 30.0)]
        self._circle_inputs = []
        for i, (label, default) in enumerate(fields_c):
            g1.addWidget(QLabel(label), i, 0)
            sb = QDoubleSpinBox()
            sb.setRange(-400, 400)
            sb.setDecimals(1)
            sb.setValue(default)
            g1.addWidget(sb, i, 1)
            self._circle_inputs.append(sb)
        grp1.setLayout(g1)
        layout.addWidget(grp1)

        btn_circle = QPushButton('绘制圆形')
        btn_circle.clicked.connect(self._on_draw_circle)
        layout.addWidget(btn_circle)

        # Square
        grp2 = QGroupBox('画方形 (对角线)')
        g2 = QGridLayout()
        fields_s = [('起点 X:', 180.0), ('起点 Y:', -20.0), ('起点 Z:', 50.0),
                    ('终点 X:', 220.0), ('终点 Y:', 20.0), ('终点 Z:', 50.0)]
        self._square_inputs = []
        for i, (label, default) in enumerate(fields_s):
            g2.addWidget(QLabel(label), i, 0)
            sb = QDoubleSpinBox()
            sb.setRange(-400, 400)
            sb.setDecimals(1)
            sb.setValue(default)
            g2.addWidget(sb, i, 1)
            self._square_inputs.append(sb)
        grp2.setLayout(g2)
        layout.addWidget(grp2)

        btn_square = QPushButton('绘制方形')
        btn_square.clicked.connect(self._on_draw_square)
        layout.addWidget(btn_square)

        layout.addStretch()
        return w

    def _create_status_tab(self):
        w = QWidget()
        layout = QVBoxLayout(w)

        self._status_text = QTextEdit()
        self._status_text.setReadOnly(True)
        layout.addWidget(self._status_text)

        self._pos_label = QLabel('末端: ---')
        layout.addWidget(self._pos_label)

        return w

    # ---- Callbacks ----
    def _on_move_to(self):
        x, y, z = [s.value() for s in self._cart_inputs]
        self._run_trajectory_to(x, y, z)

    def _quick_move(self, pos):
        self._run_trajectory_to(*pos)

    def _on_draw_circle(self):
        cx = self._circle_inputs[0].value()
        cy = self._circle_inputs[1].value()
        cz = self._circle_inputs[2].value()
        r = self._circle_inputs[3].value()
        self._log(f'Drawing circle at ({cx},{cy},{cz}) r={r}')
        self._draw_shape('circle', cx, cy, cz, r)

    def _on_draw_square(self):
        x1, y1, z1 = [s.value() for s in self._square_inputs[:3]]
        x2, y2, z2 = [s.value() for s in self._square_inputs[3:]]
        self._log(f'Drawing square ({x1},{y1},{z1})→({x2},{y2},{z2})')
        self._draw_shape('square', x1, y1, z1, x2, y2, z2)

    def _on_joint_slider(self, idx, deg):
        self._joint_labels[idx].setText(f'{deg:.1f}°')
        if self._bridge:
            positions = self._joint_angles.copy()
            positions[idx] = np.radians(deg)
            self._bridge.send_joint_target(positions)

    def _on_home(self):
        for s in self._joint_sliders:
            s.setValue(0)
        if self._bridge:
            self._bridge.send_joint_target([0.0] * 6)

    # ---- Internal ----
    def _run_trajectory_to(self, x, y, z):
        """使用 kinematics.py IK 计算并发送轨迹"""
        if self._bridge is None:
            self._log('ERROR: ROS bridge not connected')
            return

        target = np.array([x, y, z], dtype=float)
        current = end_effector_xyz(np.array(self._joint_angles))
        q_target = inverse_kinematics(target, seed=np.array(self._joint_angles))

        if q_target is None:
            self._log(f'IK failed for ({x:.1f}, {y:.1f}, {z:.1f})')
            return

        waypoints = interpolate_linear(current, target, step=2.0)
        q_waypoints = []
        seed = np.array(self._joint_angles)
        for wp in waypoints:
            q = inverse_kinematics(wp, seed=seed)
            if q is not None:
                q_waypoints.append(q.tolist())
                seed = q

        if q_waypoints:
            self._bridge.send_trajectory(q_waypoints)
            self._joint_angles = q_waypoints[-1]
            self._log(f'Moving to ({x:.1f}, {y:.1f}, {z:.1f}) — '
                      f'{len(q_waypoints)} points')

    def _draw_shape(self, shape, *args):
        if self._bridge is None:
            self._log('ERROR: ROS bridge not connected')
            return

        if shape == 'circle':
            cx, cy, cz, r = args
            # Generate circle waypoints
            waypoints = []
            for ang in np.linspace(0, 2 * np.pi, 73):  # 5° steps
                waypoints.append((cx + r * np.cos(ang),
                                  cy + r * np.sin(ang), cz))
            waypoints.append(waypoints[0])  # close
        elif shape == 'square':
            x1, y1, z1, x2, y2, z2 = args
            corners = [
                (x1, y1, z1), (x2, y1, z1),
                (x2, y2, z1), (x1, y2, z1), (x1, y1, z1),
            ]
            waypoints = []
            for i in range(len(corners) - 1):
                pts = interpolate_linear(corners[i], corners[i + 1], step=2.0)
                waypoints.extend(pts)
        else:
            return

        q_waypoints = []
        seed = np.array(self._joint_angles)
        for wp in waypoints:
            q = inverse_kinematics(wp, seed=seed)
            if q is not None:
                q_waypoints.append(q.tolist())
                seed = q

        if q_waypoints:
            self._bridge.send_trajectory(q_waypoints)
            self._joint_angles = q_waypoints[-1]
            self._log(f'Shape: {len(q_waypoints)} trajectory points sent')

    def _log(self, msg):
        self._status_text.append(msg)

    def set_bridge(self, bridge):
        self._bridge = bridge
        bridge.joint_state_signal.connect(self._on_joint_state)

    @Slot(list)
    def _on_joint_state(self, positions):
        self._joint_angles = list(positions)
        # Update slider values (block signals to avoid loopback)
        for i, pos in enumerate(positions):
            deg = np.degrees(pos)
            self._joint_sliders[i].blockSignals(True)
            self._joint_sliders[i].setValue(int(deg * 10))
            self._joint_sliders[i].blockSignals(False)
            self._joint_labels[i].setText(f'{deg:.1f}°')

        xyz = end_effector_xyz(np.array(positions))
        self._pos_label.setText(
            f'末端: X={xyz[0]:.1f}  Y={xyz[1]:.1f}  Z={xyz[2]:.1f} mm')


def ros_spin(bridge):
    """在独立线程中运行 ROS2 spin"""
    rclpy.spin(bridge)


def main():
    rclpy.init()
    app = QApplication(sys.argv)

    gui = ArmGUI()
    bridge = ROS2Bridge()
    gui.set_bridge(bridge)

    # Start ROS2 spin in background thread
    thread = threading.Thread(target=ros_spin, args=(bridge,), daemon=True)
    thread.start()

    gui.show()

    try:
        ret = app.exec()
    finally:
        bridge.destroy_node()
        rclpy.shutdown()

    sys.exit(ret)


if __name__ == '__main__':
    main()
