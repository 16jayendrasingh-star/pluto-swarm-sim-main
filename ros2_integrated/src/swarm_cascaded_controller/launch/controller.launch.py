from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    return LaunchDescription([Node(
        package='swarm_cascaded_controller',executable='controller_node',
        name='swarm_cascaded_controller',output='screen',
        parameters=[os.path.join(get_package_share_directory('swarm_cascaded_controller'),'config','controller.yaml')])])
