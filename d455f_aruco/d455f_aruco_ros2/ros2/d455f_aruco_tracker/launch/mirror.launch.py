"""Run a dedicated Gazebo scene and the physical or replay marker subscriber."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package = 'd455f_aruco_tracker'
    world = str(Path(get_package_share_directory(package)) / 'worlds' / 'mirror.sdf')
    gui = LaunchConfiguration('gui')
    numeric = ('yaw_deg', 'offset_x_m', 'offset_y_m', 'offset_z_m')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('topic', default_value='/d455f/markers'),
        DeclareLaunchArgument('marker_id', default_value='-1', description='Auto (-1) or a fixed ArUco ID (0–3)'),
        DeclareLaunchArgument('floor_frame', default_value='startup_floor_fixed_mount'),
        *[DeclareLaunchArgument(name, default_value='0.0') for name in numeric],
        ExecuteProcess(cmd=['gz', 'sim', '-r', world], condition=IfCondition(gui), output='screen'),
        ExecuteProcess(cmd=['gz', 'sim', '-s', '-r', world], condition=UnlessCondition(gui), output='screen'),
        Node(package=package, executable='mirror_node', output='screen',
             remappings=[('/d455f/markers', LaunchConfiguration('topic'))],
             parameters=[{'floor_frame': LaunchConfiguration('floor_frame'),
                          'marker_id': ParameterValue(LaunchConfiguration('marker_id'), value_type=int),
                          **{name: ParameterValue(LaunchConfiguration(name), value_type=float)
                             for name in numeric}}]),
    ])
