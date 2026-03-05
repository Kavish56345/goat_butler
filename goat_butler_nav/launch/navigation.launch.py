"""
navigation.launch.py  — Phase B: Autonomous Navigation with Saved Map
======================================================================
Launches:
  1. Ignition Gazebo cafe world + GOAT Butler robot (via spawn_robot.launch.py)
  2. nav2_bringup (full Nav2 stack with AMCL + map_server)
  3. RViz with Nav2 default view

Usage:
  ros2 launch goat_butler_nav navigation.launch.py \\
      map:=/absolute/path/to/cafe_map.yaml

Then in RViz:
  - Click "2D Pose Estimate" → click robot's starting position on map
  - Click "Nav2 Goal"       → click destination (e.g., Table 1)

The robot will plan a path and drive autonomously.

NOTE: Update goat_butler_logic/config/cafe_config.yaml with the real
Gazebo (x,y) coordinates of Kitchen and tables you read from the map.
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
    pkg_nav2 = get_package_share_directory('nav2_bringup')
    pkg_desc = get_package_share_directory('goat_butler_description')

    nav2_params_file = os.path.join(pkg_nav, 'config', 'nav2_params.yaml')

    # ------------------------------------------------------------------ #
    # Arguments                                                            #
    # ------------------------------------------------------------------ #
    declare_map = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(pkg_nav, 'maps', 'cafe_map.yaml'),
        description='Full path to the cafe_map.yaml file saved during SLAM phase')

    declare_x   = DeclareLaunchArgument('x',   default_value='0.0')
    declare_y   = DeclareLaunchArgument('y',   default_value='-5.0',
                                        description='Spawn inside cafe (y=-5 avoids doorway)')
    declare_yaw = DeclareLaunchArgument('yaw', default_value='0.0')

    map_yaml = LaunchConfiguration('map')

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
    # 2. Nav2 Bringup (AMCL + map_server + planners + controllers)        #
    # ------------------------------------------------------------------ #
    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'use_sim_time':  'True',
            'map':           map_yaml,
            'params_file':   nav2_params_file,
            # AMCL handles localisation — no SLAM
            'slam':          'False',
            'autostart':     'True',
        }.items()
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
                   os.path.join(pkg_nav2, 'rviz', 'nav2_default_view.rviz')],
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        declare_map,
        declare_x, declare_y, declare_yaw,
        spawn_robot,
        nav2_bringup,
        rviz,
    ])
