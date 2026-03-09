"""
navigation.launch.py  — Phase B: Autonomous Navigation with Saved Map
======================================================================
Launches:
  1. Ignition Gazebo + butler_v1 robot (via butler_v1_description/gazebo.launch.py)
  2. nav2_bringup (full Nav2 stack with AMCL + map_server)
  3. RViz with Nav2 default view

Usage:
  ros2 launch goat_butler_nav navigation.launch.py \
      map:=/absolute/path/to/butler_map.yaml

Then in RViz:
  - Click "2D Pose Estimate" → click robot's starting position on map
  - Click "Nav2 Goal"       → click destination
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
    pkg_desc = get_package_share_directory('butler_v1_description')   # ← butler_v1

    nav2_params_file = os.path.join(pkg_nav, 'config', 'nav2_params.yaml')

    # ------------------------------------------------------------------ #
    # Arguments                                                            #
    # ------------------------------------------------------------------ #
    declare_map = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(pkg_nav, 'maps', 'butler_map.yaml'),
        description='Full path to the map YAML saved during SLAM phase')

    declare_x   = DeclareLaunchArgument('x',   default_value='0.0')
    declare_y   = DeclareLaunchArgument('y',   default_value='0.0')
    declare_yaw = DeclareLaunchArgument('yaw', default_value='0.0')

    map_yaml = LaunchConfiguration('map')

    # ------------------------------------------------------------------ #
    # 1. Simulation (butler_v1 in Gazebo)                                 #
    # ------------------------------------------------------------------ #
    spawn_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_desc, 'launch', 'gazebo.launch.py')),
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
