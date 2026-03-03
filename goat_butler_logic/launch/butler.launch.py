#!/usr/bin/env python3
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import TimerAction


def generate_launch_description():

    turtlesim_node = Node(
        package='turtlesim',
        executable='turtlesim_node',
        name='turtlesim',
        output='screen',
    )

    # Butler brain starts 3s after turtlesim so /turtle1/pose is ready
    butler_node = TimerAction(
        period=3.0,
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
        turtlesim_node,
        butler_node,
    ])
