"""
Launch Gazebo + 6-axis arm with ros2_control.

用法:
  ros2 launch arm_description sim.launch.py                      # 默认圆柱视觉
  ros2 launch arm_description sim.launch.py use_mesh:=1          # 加载 DAE 模型

坐标系 (base_link 原点):
  X → 红色 (前方), Y → 绿色 (左侧), Z → 蓝色 (上方)
  底座底面位于 z=0，坐标轴指示器在地面上方 5mm 处。
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, ExecuteProcess, TimerAction
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('arm_description')

    use_mesh = LaunchConfiguration('use_mesh', default='0')

    # URDF via xacro — pass use_mesh property
    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]),
        ' ',
        PathJoinSubstitution([pkg_share, 'urdf', 'arm.xacro']),
        ' use_mesh:=', use_mesh,
    ])
    robot_description = {'robot_description': ParameterValue(robot_description_content, value_type=str)}

    robot_controllers = PathJoinSubstitution([pkg_share, 'config', 'arm_controllers.yaml'])

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description],
    )

    # Use custom world with ground plane so z=0 is visible
    world_file = PathJoinSubstitution([pkg_share, 'worlds', 'arm_world.sdf'])
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])
        ]),
        launch_arguments=[('gz_args', ['-r ', world_file])],
    )

    # base_link 原点在底座底面中心，spawn 在 z=0 使底面贴地
    gz_spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-topic', 'robot_description',
                   '-name', 'six_axis_arm',
                   '-x', '0', '-y', '0', '-z', '0'],
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/world/arm_world/model/six_axis_arm/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model'],
        output='screen',
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
    )

    joint_trajectory_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_trajectory_controller',
            '--param-file', robot_controllers,
        ],
    )

    # After controllers are loaded, set initial "上凸" pose
    set_initial_pose = ExecuteProcess(
        cmd=['ros2', 'action', 'send_goal',
             '/joint_trajectory_controller/follow_joint_trajectory',
             'control_msgs/action/FollowJointTrajectory',
             '{trajectory: {joint_names: [joint1, joint2, joint3, joint4, joint5, joint6], points: [{positions: [0.0, 0.8, -0.8, 0.0, -0.3, 0.0], time_from_start: {sec: 2, nanosec: 0}}]}}',
             '-t', '10'],
        output='screen',
    )
    delayed_initial_pose = TimerAction(
        period=3.0,
        actions=[set_initial_pose],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_mesh', default_value='false',
                              description='Use DAE mesh models instead of cylinders'),
        gz_sim,
        bridge,
        robot_state_publisher,
        gz_spawn_entity,
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=gz_spawn_entity,
                on_exit=[joint_state_broadcaster_spawner],
            )
        ),
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=joint_state_broadcaster_spawner,
                on_exit=[joint_trajectory_controller_spawner],
            )
        ),
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=joint_trajectory_controller_spawner,
                on_exit=[delayed_initial_pose],
            )
        ),
    ])
