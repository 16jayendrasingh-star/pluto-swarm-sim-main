from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    task_arg = DeclareLaunchArgument(
        'task',
        default_value='both',
        choices=['line', 'circle', 'both'],
        description='Formation mission task (line, circle, or both)'
    )
    drones_arg = DeclareLaunchArgument(
        'drones',
        default_value='4',
        description='Number of drones in swarm'
    )
    gui_arg = DeclareLaunchArgument(
        'gui',
        default_value='true',
        description='Launch PyBullet with GUI window'
    )
    orbit_speed_arg = DeclareLaunchArgument(
        'orbit_speed',
        default_value='0.65',
        description='Orbit angular velocity (rad/s)'
    )

    sim_node = Node(
        package='pybullet_swarm',
        executable='sim_node',
        name='sim_node',
        output='screen',
        parameters=[{
            'num_drones': LaunchConfiguration('drones'),
            'task_mode': LaunchConfiguration('task'),
            'gui': LaunchConfiguration('gui'),
        }]
    )

    tracker_node = Node(
        package='pybullet_swarm',
        executable='tracker_node',
        name='tracker_node',
        output='screen',
        parameters=[{
            'num_drones': LaunchConfiguration('drones'),
            'task_mode': LaunchConfiguration('task'),
        }]
    )

    planner_node = Node(
        package='pybullet_swarm',
        executable='planner_node',
        name='planner_node',
        output='screen',
        parameters=[{
            'num_drones': LaunchConfiguration('drones'),
            'task_mode': LaunchConfiguration('task'),
            'orbit_speed': LaunchConfiguration('orbit_speed'),
        }]
    )

    return LaunchDescription([
        task_arg,
        drones_arg,
        gui_arg,
        orbit_speed_arg,
        sim_node,
        tracker_node,
        planner_node,
    ])
