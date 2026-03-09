#!/usr/bin/env python3
"""
butler_nav.launch.py  — GoAt Butler with Nav2 Navigation
=========================================================
Launches the FULL autonomous navigation stack + butler brain:
  1. navigation.launch.py (goat_butler_nav)
       → Ignition Gazebo cafe world + GOAT Butler robot
       → Nav2 bringup (AMCL + map_server + planners + controllers)
       → RViz with Nav2 default view
  2. butler_node (goat_butler_logic)
       → Behavior Tree brain that sends NavigateToPose goals to Nav2

Identical BT logic to butler.launch.py (TurtleSim version).
Only the navigation back-end differs: Nav2 instead of TurtleSim P-controller.

Usage:
  ros2 launch goat_butler_logic butler_nav.launch.py

  # To use a custom map:
  ros2 launch goat_butler_logic butler_nav.launch.py \\
      map:=/absolute/path/to/cafe_map.yaml

After launch:
  1. In RViz: click "2D Pose Estimate" → set robot's initial position on map
  2. Send an order via GUI:
       ros2 run goat_butler_logic butler_gui
  3. Or publish manually:
       ros2 topic pub /order goat_butler_interfaces/msg/Order \\
           '{status: "new", table_ids: ["table1", "table2"]}'

NOTE: butler_node waits 10 s after Nav2 starts so the /navigate_to_pose
action server is fully ready before the first BT tick.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    pkg_nav  = get_package_share_directory('goat_butler_nav')

    # ------------------------------------------------------------------ #
    # Arguments (forwarded to navigation.launch.py)                       #
    # ------------------------------------------------------------------ #
    declare_map = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(pkg_nav, 'maps', 'cafe_map.yaml'),
        description='Full path to the cafe_map.yaml saved during SLAM phase')

    declare_x   = DeclareLaunchArgument('x',   default_value='0.0')
    declare_y   = DeclareLaunchArgument('y',   default_value='-5.0',
                                        description='Spawn inside cafe (y=-5 avoids doorway)')
    declare_yaw = DeclareLaunchArgument('yaw', default_value='0.0')

    # ------------------------------------------------------------------ #
    # 1. Full navigation stack (Gazebo + robot + Nav2 + RViz)            #
    # ------------------------------------------------------------------ #
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav, 'launch', 'navigation.launch.py')),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'x':   LaunchConfiguration('x'),
            'y':   LaunchConfiguration('y'),
            'yaw': LaunchConfiguration('yaw'),
        }.items()
    )

    # ------------------------------------------------------------------ #
    # 2. Butler brain — delayed 10 s so Nav2 action server is ready      #
    # ------------------------------------------------------------------ #
    # Nav2 typically takes 5–8 s to fully start; 10 s is safe margin.
    butler_node = TimerAction(
        period=10.0,
        actions=[
            Node(
                package='goat_butler_logic',
                executable='butler_node',
                name='butler_node',
                output='screen',
                emulate_tty=True,
            )
        ]
    )

    # NOTE: Run the GUI separately in its own terminal:
    #   ros2 run goat_butler_logic butler_gui
    # Tkinter requires a terminal-inherited DISPLAY and crashes as a launch subprocess.

    return LaunchDescription([
        declare_map,
        declare_x, declare_y, declare_yaw,
        navigation,
        butler_node,
    ])
