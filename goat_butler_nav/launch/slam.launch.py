"""
slam.launch.py  — Phase A: Build the Cafe Map
================================================
Launches:
  1. Ignition Gazebo cafe world + GOAT Butler robot (via spawn_robot.launch.py)
  2. slam_toolbox in online async mode  →  publishes /map and /map_metadata
  3. RViz with a Navigation2-friendly config

Usage:
  ros2 launch goat_butler_nav slam.launch.py

Then drive the robot with:
  ros2 run teleop_twist_keyboard teleop_twist_keyboard

When the map in RViz looks complete, save it:
  ros2 run nav2_map_server map_saver_cli -f <path>/goat_butler_nav/maps/cafe_map

IMPORTANT: After saving, note the (x,y) coordinates of Kitchen / Table
locations in RViz and update goat_butler_logic/config/cafe_config.yaml.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    pkg_nav  = get_package_share_directory('goat_butler_nav')
    pkg_desc = get_package_share_directory('goat_butler_description')

    slam_params_file = os.path.join(pkg_nav, 'config', 'slam_params.yaml')

    # ------------------------------------------------------------------ #
    # Arguments                                                            #
    # ------------------------------------------------------------------ #
    declare_x   = DeclareLaunchArgument('x',   default_value='0.0')
    declare_y   = DeclareLaunchArgument('y',   default_value='-5.0',
                                        description='Spawn inside cafe (y=-5 avoids doorway)')
    declare_yaw = DeclareLaunchArgument('yaw', default_value='0.0')

    # ------------------------------------------------------------------ #
    # 1. Simulation (cafe world + robot + bridge)                         #
    # ------------------------------------------------------------------ #
    spawn_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_desc, 'launch', 'spawn_robot.launch.py')),
        launch_arguments={
            'x':   LaunchConfiguration('x'),
            'y':   LaunchConfiguration('y'),
            'yaw': LaunchConfiguration('yaw'),
        }.items()
    )

    # ------------------------------------------------------------------ #
    # 2. SLAM Toolbox (online async — builds map while driving)           #
    # ------------------------------------------------------------------ #
    slam_toolbox = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_params_file, {'use_sim_time': True}],
    )

    # ------------------------------------------------------------------ #
    # 3. RViz                                                             #
    # ------------------------------------------------------------------ #
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d',
                   os.path.join(get_package_share_directory('nav2_bringup'),
                                'rviz', 'nav2_default_view.rviz')],
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        declare_x, declare_y, declare_yaw,
        spawn_robot,
        slam_toolbox,
        rviz,
    ])
