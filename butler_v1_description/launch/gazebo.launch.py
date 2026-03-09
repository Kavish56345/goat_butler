import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction, DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro

def generate_launch_description():

    pkg_desc = get_package_share_directory('butler_v1_description')
    pkg_cafe = get_package_share_directory('goat_cafe')

    robot_description_file = os.path.join(pkg_desc, 'urdf', 'butler_v1.xacro')
    robot_description_config = xacro.process_file(robot_description_file)
    robot_description = {'robot_description': robot_description_config.toxml()}

    # Cafe world (already includes the Sensors system plugin)
    world_file = os.path.join(pkg_cafe, 'worlds', 'cafe_world.sdf')

    # Resource paths so Ignition resolves model:// URIs for the cafe models
    cafe_models         = os.path.join(pkg_cafe, 'models')
    cafe_textures       = os.path.join(pkg_cafe, 'models', 'cafe', 'materials', 'textures')
    cafe_table_textures = os.path.join(pkg_cafe, 'models', 'cafe_table', 'materials', 'textures')
    pkg_desc_parent     = os.path.dirname(pkg_desc)   # for model://butler_v1_description/...

    resource_path = ':'.join([cafe_models, cafe_textures, cafe_table_textures, pkg_desc_parent])

    # --- Launch args ---
    declare_x   = DeclareLaunchArgument('x',   default_value='0.0')
    declare_y   = DeclareLaunchArgument('y',   default_value='0.0',
                                        description='Spawn Y (use e.g. -5.0 inside cafe)')
    declare_yaw = DeclareLaunchArgument('yaw', default_value='0.0')
    x   = LaunchConfiguration('x')
    y   = LaunchConfiguration('y')
    yaw = LaunchConfiguration('yaw')

    # --- Set Ignition resource paths before launching Gazebo ---
    set_resource_path     = SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH',    resource_path)
    set_ign_resource_path = SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', resource_path)

    # --- Ignition Gazebo (Fortress) with cafe world ---
    gazebo = ExecuteProcess(
        cmd=['ign', 'gazebo', '-r', world_file],
        output='screen',
    )

    # --- Robot State Publisher ---
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[robot_description, {'use_sim_time': True}],
    )

    # --- Spawn robot (delayed 3 s while Ignition loads) ---
    spawn_robot = TimerAction(
        period=3.0,
        actions=[Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-topic', '/robot_description',
                '-name',  'butler_v1',
                '-allow_renaming', 'false',
                '-x', x, '-y', y,
                '-z', '0.32',
                '-Y', yaw,
            ],
            output='screen'
        )]
    )

    # --- ROS <-> Ignition Bridge (Fortress / ign-gazebo-6 syntax) ---
    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
            '/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
            '/tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
            '/joint_states@sensor_msgs/msg/JointState[ignition.msgs.Model',
        ],
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        declare_x, declare_y, declare_yaw,
        set_resource_path,
        set_ign_resource_path,
        gazebo,
        robot_state_publisher,
        spawn_robot,
        ros_gz_bridge,
    ])
