"""
spawn_robot.launch.py
----------------------
Spawns the GOAT Butler robot inside the goat_cafe Ignition Gazebo world.

Self-contained: sets ONE combined GZ_SIM_RESOURCE_PATH BEFORE launching
Ignition, so all model:// URIs (cafe, cafe_table, robot mesh) resolve.

GZ_SIM_RESOURCE_PATH includes:
  - goat_cafe/models/                    → model://cafe, model://cafe_table
  - cafe/materials/textures/             → cafe building textures
  - cafe_table/materials/textures/       → table textures
  - parent of goat_butler_description/   → model://goat_butler_description/meshes/...

Topics bridged (Ignition ↔ ROS 2):
  /cmd_vel      geometry_msgs/Twist    ROS → Ignition
  /odom         nav_msgs/Odometry      Ignition → ROS
  /scan         sensor_msgs/LaserScan  Ignition → ROS
  /imu          sensor_msgs/Imu        Ignition → ROS
  /tf           tf2_msgs/TFMessage     Ignition → ROS
  /joint_states sensor_msgs/JointState Ignition → ROS
  /clock        rosgraph_msgs/Clock    Ignition → ROS
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    # ------------------------------------------------------------------ #
    # Paths                                                                #
    # ------------------------------------------------------------------ #
    pkg_desc = get_package_share_directory('goat_butler_description')
    pkg_cafe = get_package_share_directory('goat_cafe')

    urdf_file  = os.path.join(pkg_desc, 'urdf', 'goat_butler.urdf.xacro')
    world_file = os.path.join(pkg_cafe, 'worlds', 'cafe_world.sdf')

    # Cafe resources
    cafe_models         = os.path.join(pkg_cafe, 'models')
    cafe_textures       = os.path.join(pkg_cafe, 'models', 'cafe',       'materials', 'textures')
    cafe_table_textures = os.path.join(pkg_cafe, 'models', 'cafe_table', 'materials', 'textures')

    # os.path.dirname(pkg_desc) gives:
    #   .../install/goat_butler_description/share/
    # Ignition finds model://goat_butler_description/meshes/robot_base.stl
    # by looking for 'goat_butler_description' folder inside resource paths.
    pkg_desc_parent = os.path.dirname(pkg_desc)

    resource_path = ':'.join([
        cafe_models,
        cafe_textures,
        cafe_table_textures,
        pkg_desc_parent,    # ← key fix: resolves model://goat_butler_description/...
    ])

    # ------------------------------------------------------------------ #
    # Launch Arguments                                                     #
    # ------------------------------------------------------------------ #
    declare_x   = DeclareLaunchArgument('x',   default_value='0.0', description='Spawn X')
    declare_y   = DeclareLaunchArgument('y',   default_value='0.0', description='Spawn Y')
    declare_yaw = DeclareLaunchArgument('yaw', default_value='0.0', description='Spawn Yaw')

    x   = LaunchConfiguration('x')
    y   = LaunchConfiguration('y')
    yaw = LaunchConfiguration('yaw')

    # ------------------------------------------------------------------ #
    # Environment (set before Ignition starts)                            #
    # ------------------------------------------------------------------ #
    set_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH', value=resource_path)
    set_ign_resource_path = SetEnvironmentVariable(
        name='IGN_GAZEBO_RESOURCE_PATH', value=resource_path)

    # ------------------------------------------------------------------ #
    # 1. Launch Ignition Gazebo                                           #
    # ------------------------------------------------------------------ #
    start_ignition = ExecuteProcess(
        cmd=['ign', 'gazebo', world_file, '-r'],
        output='screen',
    )

    # ------------------------------------------------------------------ #
    # 2. Robot State Publisher                                            #
    # ------------------------------------------------------------------ #
    robot_description = ParameterValue(
        Command(['xacro ', urdf_file]), value_type=str)

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }]
    )

    # ------------------------------------------------------------------ #
    # 3. Spawn robot (delayed 3 s while Ignition loads)                  #
    # ------------------------------------------------------------------ #
    spawn_robot = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='ros_gz_sim',
                executable='create',
                arguments=[
                    '-name',  'goat_butler',
                    '-topic', '/robot_description',
                    '-x', x, '-y', y,
                    '-z', '0.19',
                    '-Y', yaw,
                ],
                output='screen',
            )
        ]
    )

    # ------------------------------------------------------------------ #
    # 4. ROS <-> Ignition Bridge                                          #
    # ------------------------------------------------------------------ #
    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
            '/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
            '/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU',
            '/tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
            '/joint_states@sensor_msgs/msg/JointState[ignition.msgs.Model',
        ],
        parameters=[{'use_sim_time': True}],
    )

    # ------------------------------------------------------------------ #
    # Launch Description                                                   #
    # ------------------------------------------------------------------ #
    return LaunchDescription([
        declare_x, declare_y, declare_yaw,
        set_resource_path,
        set_ign_resource_path,
        start_ignition,
        robot_state_publisher,
        spawn_robot,
        ros_gz_bridge,
    ])
