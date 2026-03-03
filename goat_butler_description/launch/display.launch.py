"""
display.launch.py
------------------
Visualise the GOAT Butler robot in RViz (no Gazebo required).
Useful for checking the URDF, TF tree, and sensor frame positions.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    pkg_share = get_package_share_directory('goat_butler_description')
    urdf_file = os.path.join(pkg_share, 'urdf', 'goat_butler.urdf.xacro')

    declare_gui = DeclareLaunchArgument(
        name='gui', default_value='True',
        description='Use joint_state_publisher_gui instead of joint_state_publisher')

    gui = LaunchConfiguration('gui')

    robot_description = ParameterValue(Command(['xacro ', urdf_file]), value_type=str)

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
        output='screen',
    )

    joint_state_publisher = Node(
        condition=IfCondition(gui),
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
    )

    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
    )

    return LaunchDescription([
        declare_gui,
        robot_state_publisher,
        joint_state_publisher,
        rviz2,
    ])
