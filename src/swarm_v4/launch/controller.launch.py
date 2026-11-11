"""ROS 2 launch description for Swarm Cascaded Controller node.

WHAT THIS FILE DOES:
  Launches the `controller_node` from the `swarm_v4` package.

HOW IT WORKS:
  Resolves the installation path for the package share directory and configures the node
  with parameters from `config/controller.yaml` (PID gains, loop frequencies, safety thresholds).
"""
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


# Constructs the ROS 2 launch description launching the swarm cascaded controller node.
def generate_launch_description():
    return LaunchDescription([Node(
        package='swarm_v4',executable='controller_node',
        name='swarm_cascaded_controller',output='screen',
        parameters=[os.path.join(get_package_share_directory('swarm_v4'),'config','controller.yaml')])])
