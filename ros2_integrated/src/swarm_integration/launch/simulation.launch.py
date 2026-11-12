"""Sensor->GCS V3->planner->PID->(synthetic or PyBullet plant)->sensors.

Only simulation topics are connected; no hardware command bridge is started.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import json
import os


def _start(context):
    n = int(LaunchConfiguration('drones').perform(context))
    task = LaunchConfiguration('task').perform(context)
    wave = float(LaunchConfiguration('wave_seconds').perform(context))
    dropout = float(LaunchConfiguration('dropout_start').perform(context))
    lag = float(LaunchConfiguration('plant_lag').perform(context))
    simulator = LaunchConfiguration('simulator').perform(context)
    schedule = LaunchConfiguration('schedule').perform(context)
    headon_start = float(LaunchConfiguration('inject_headon_start').perform(context))
    headon_speed = float(LaunchConfiguration('headon_speed').perform(context))
    gui_str = LaunchConfiguration('gui').perform(context).lower()
    gui = gui_str in ('true', '1', 'yes')
    wind_str = LaunchConfiguration('enable_wind').perform(context).lower()
    enable_wind = wind_str in ('true', '1', 'yes')
    wind_x = float(LaunchConfiguration('wind_mean_x').perform(context))
    wind_y = float(LaunchConfiguration('wind_mean_y').perform(context))
    wind_gust = float(LaunchConfiguration('wind_gust_amp').perform(context))

    if n < 4 or n > 10:
        raise ValueError('drones must be 4 to 10')
    if task not in ('line', 'circle'):
        raise ValueError('task must be line or circle')
    if schedule not in ('parallel', 'sequential'):
        raise ValueError('schedule must be parallel or sequential')

    ids = [f'D{i+1}' for i in range(n)]
    cfg = os.path.join(
        get_package_share_directory('swarm_cascaded_controller'),
        'config',
        'controller.yaml'
    )
    common = {'drone_ids': ids, 'command_delay_s': 0.03, 'use_sim_time': False}

    viewer = LaunchConfiguration('viewer').perform(context).lower()
    if not gui:
        viewer = 'none'
    thrust_scale = float(LaunchConfiguration('thrust_scale').perform(context))
    tau_motor = float(LaunchConfiguration('tau_motor_s').perform(context))
    twr = float(LaunchConfiguration('twr').perform(context))

    if simulator == 'sdf':
        plant_node = Node(
            package='swarm_integration',
            executable='sdf_plant_node',
            name='swarm_sdf_plant',
            output='screen',
            parameters=[{
                'drone_ids': ids,
                'viewer': viewer,
                'use_sim_time': False,
                'camera_dropout_start_s': dropout,
                'inject_headon_start_s': headon_start,
                'headon_speed': headon_speed,
                'enable_wind': enable_wind,
                'wind_mean_x': wind_x,
                'wind_mean_y': wind_y,
                'wind_gust_amp': wind_gust,
                'thrust_scale': thrust_scale,
                'tau_motor_s': tau_motor,
                'twr': twr,
            }]
        )
    elif simulator == 'pybullet':
        plant_node = Node(
            package='swarm_integration',
            executable='pybullet_plant_node',
            name='swarm_pybullet_plant',
            output='screen',
            parameters=[{
                'drone_ids': ids,
                'gui': gui,
                'use_sim_time': False,
                'camera_dropout_start_s': dropout,
                'enable_wind': enable_wind,
                'wind_mean_x': wind_x,
                'wind_mean_y': wind_y,
                'wind_gust_amp': wind_gust,
            }]
        )
    else:
        plant_node = Node(
            package='swarm_integration',
            executable='plant_node',
            name='swarm_synthetic_plant',
            output='screen',
            parameters=[{
                'drone_ids': ids,
                'use_sim_time': False,
                'camera_dropout_start_s': dropout,
                'plant_lag_s': lag,
                'inject_headon_start_s': headon_start,
                'headon_speed': headon_speed
            }]
        )

    run_dir = LaunchConfiguration('log_dir').perform(context)
    enable_log = LaunchConfiguration('log').perform(context).lower() in ('true', '1', 'yes')
    config = {
        'drones': n, 'task': task, 'schedule': schedule, 'wave_seconds': wave, 'simulator': simulator,
        'viewer': viewer, 'gui': gui, 'enable_wind': enable_wind, 'wind_mean_x': wind_x,
        'wind_mean_y': wind_y, 'wind_gust_amp': wind_gust, 'dropout_start': dropout,
        'inject_headon_start': headon_start, 'headon_speed': headon_speed, 'plant_lag(legacy)': lag,
        'thrust_scale': thrust_scale, 'tau_motor_s': tau_motor, 'twr': twr, 'command_delay_s': 0.03,
    }
    logger = [Node(
        package='swarm_integration', executable='logger_node', name='swarm_sim_logger',
        output='screen',
        parameters=[{'drone_ids': ids, 'run_dir': run_dir, 'config_json': json.dumps(config, default=str),
                     'use_sim_time': False}])] if enable_log else []

    return logger + [
        plant_node,
        Node(
            package='swarm_integration',
            executable='estimator_node',
            name='swarm_gcs_v3',
            output='screen',
            parameters=[common]
        ),
        Node(
            package='swarm_integration',
            executable='planner_node',
            name='swarm_trajectory_planner',
            output='screen',
            parameters=[{**common, 'task': task, 'auto_stop_wave_after_s': wave, 'acquisition_schedule': schedule}]
        ),
        Node(
            package='swarm_cascaded_controller',
            executable='controller_node',
            name='swarm_cascaded_controller',
            output='screen',
            parameters=[cfg, {**common, 'enable_preview': True}]
        ),
        Node(
            package='swarm_integration',
            executable='metrics_node',
            name='swarm_bench_metrics',
            output='screen',
            parameters=[{'drone_ids': ids, 'use_sim_time': False}]
        )
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('drones', default_value='4', description='4..10 drones'),
        DeclareLaunchArgument('task', default_value='circle', description='line or circle'),
        DeclareLaunchArgument('wave_seconds', default_value='8.0', description='stop wave after N seconds, 0=never'),
        DeclareLaunchArgument('schedule', default_value='parallel', choices=['parallel', 'sequential'], description='acquisition schedule: parallel or sequential'),
        DeclareLaunchArgument('dropout_start', default_value='-1.0', description='seconds into simulation to drop camera, -1 disables'),
        DeclareLaunchArgument('inject_headon_start', default_value='-1.0', description='seconds into simulation to inject head-on disturbance, -1 disables'),
        DeclareLaunchArgument('headon_speed', default_value='0.30', description='relative closing speed for head-on disturbance (m/s)'),
        DeclareLaunchArgument('plant_lag', default_value='0.075', description='toy plant acceleration lag, seconds'),
        DeclareLaunchArgument('simulator', default_value='sdf', choices=['synthetic', 'pybullet', 'sdf'], description='sdf = 6-DoF Pluto 1.2 SDF model (default); pybullet = legacy lag model; synthetic = toy point mass'),
        DeclareLaunchArgument('log', default_value='true', description='write a per-run log folder (simulation_log.txt, summary.txt, timeseries.csv)'),
        DeclareLaunchArgument('log_dir', default_value='', description='run log folder; empty = ~/swarm_sim_logs/run_<timestamp>_<N>drones'),
        DeclareLaunchArgument('viewer', default_value='pybullet', choices=['none', 'pybullet', 'gazebo'], description='render-only viewer for simulator:=sdf (ignored when gui:=false)'),
        DeclareLaunchArgument('thrust_scale', default_value='1.0', description='sdf plant: <1 = weak battery / mis-calibrated hover throttle'),
        DeclareLaunchArgument('tau_motor_s', default_value='0.030', description='sdf plant: rotor speed time constant (ASSUMED until measured)'),
        DeclareLaunchArgument('twr', default_value='2.0', description='sdf plant: max thrust / weight (ASSUMED until measured)'),
        DeclareLaunchArgument('gui', default_value='true', description='enable 3D visual window for pybullet'),
        DeclareLaunchArgument('enable_wind', default_value='true', description='enable external wind disturbances'),
        DeclareLaunchArgument('wind_mean_x', default_value='0.40', description='mean wind velocity in X (m/s)'),
        DeclareLaunchArgument('wind_mean_y', default_value='0.20', description='mean wind velocity in Y (m/s)'),
        DeclareLaunchArgument('wind_gust_amp', default_value='0.15', description='wind gust amplitude (m/s). 0.30 is a stress case: it trips the planner tracking_slow_m=7.5 cm RECOVERY loop with the realistic SDF plant'),
        OpaqueFunction(function=_start)
    ])
