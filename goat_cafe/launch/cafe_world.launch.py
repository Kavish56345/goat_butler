"""
cafe_world.launch.py
---------------------
Launch the goat_cafe world in Ignition Gazebo (Gazebo Sim) on ROS 2 Humble.

Resource path strategy:
  - GZ_SIM_RESOURCE_PATH includes:
      1. models/          → resolves model://cafe, model://cafe_table URIs
      2. models/cafe/materials/textures/          → resolves cafe textures in .dae
      3. models/cafe_table/materials/textures/    → resolves table textures in .dae
  - Both GZ_SIM_RESOURCE_PATH and IGN_GAZEBO_RESOURCE_PATH are set for
    compatibility across Ignition Fortress builds.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    SetEnvironmentVariable,
)
from launch.substitutions import LaunchConfiguration


def generate_launch_description():

    # ------------------------------------------------------------------ #
    # Paths                                                                #
    # ------------------------------------------------------------------ #
    pkg_share = get_package_share_directory('goat_cafe')

    world_file = os.path.join(pkg_share, 'worlds', 'cafe_world.sdf')

    models_dir              = os.path.join(pkg_share, 'models')
    cafe_textures_dir       = os.path.join(pkg_share, 'models', 'cafe',       'materials', 'textures')
    cafe_table_textures_dir = os.path.join(pkg_share, 'models', 'cafe_table', 'materials', 'textures')

    # Colon-separated list — Ignition searches all of these paths for resources
    resource_path = ':'.join([
        models_dir,
        cafe_textures_dir,
        cafe_table_textures_dir,
    ])

    # ------------------------------------------------------------------ #
    # Launch Arguments                                                     #
    # ------------------------------------------------------------------ #
    declare_world_arg = DeclareLaunchArgument(
        name='world',
        default_value=world_file,
        description='Full path to the SDF world file to load'
    )

    world = LaunchConfiguration('world')

    # ------------------------------------------------------------------ #
    # Environment Variables                                                #
    # ------------------------------------------------------------------ #
    # Primary path variable for Ignition Fortress (Humble)
    set_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=resource_path
    )

    # Legacy alias — some Fortress builds still read the IGN_ variant
    set_ign_resource_path = SetEnvironmentVariable(
        name='IGN_GAZEBO_RESOURCE_PATH',
        value=resource_path
    )

    # ------------------------------------------------------------------ #
    # Launch Ignition Gazebo                                               #
    # -r = run immediately (don't start paused)                           #
    # ------------------------------------------------------------------ #
    start_ignition_gazebo = ExecuteProcess(
        cmd=['ign', 'gazebo', world, '-r'],
        output='screen',
    )

    # ------------------------------------------------------------------ #
    # Launch Description                                                   #
    # ------------------------------------------------------------------ #
    return LaunchDescription([
        declare_world_arg,
        set_resource_path,
        set_ign_resource_path,
        start_ignition_gazebo,
    ])
