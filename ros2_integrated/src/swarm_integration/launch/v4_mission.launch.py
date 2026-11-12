"""v4 full mission in ROS 2: ground start -> RGB-D perception -> GCS fusion -> executive -> supervisor -> PID -> 6-DoF plant.

  v4_plant_node ──ground_truth──> v4_rgbd_camera_node ──images──> v4_perception_node ──detections──> estimator_node(v4)
        ^  baro / imu_heading / telemetry ─────────────────────────────────────────────────────────────┘      │
        │                                                                                           estimated_state
  rc_candidates                                                                                              v
  controller_node <──desired_trajectory/formation_status── v4_supervisor_node <──mission_trajectory── v4_executive_node
        └─ control_status (tier / emergency) ─────────────────────────┘   └─ arm_cmd (disarm) ─> plant <─ arm_cmd (arm)

SIMULATION ONLY. No hardware bridge is started.
"""
import json
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _b(s):
    return str(s).strip().lower() in ('1', 'true', 'yes', 'on')


def _start(context):
    L = lambda k: LaunchConfiguration(k).perform(context)
    n = int(L('drones'))
    if not 4 <= n <= 10:
        raise ValueError('drones must be 4..10')
    task = L('task').strip().lower()
    tasks = ['circle', 'line'] if task == 'both' else [t.strip() for t in task.split(',') if t.strip()]
    if not tasks or any(t not in ('circle', 'line') for t in tasks):
        raise ValueError('task must be circle, line, both, or a comma list such as line,circle')
    ids = [f'D{i+1}' for i in range(n)]
    seed = int(L('seed'))
    faults = L('faults_json')
    if faults.strip():
        json.loads(faults)          # fail fast on malformed JSON
    starts = L('starts_json')
    lead = 0.03
    wave = float(L('wave_seconds'))
    max_s = float(L('max_seconds'))
    gui = _b(L('gui'))
    viewer = L('viewer') if gui else 'none'
    trail_len = int(L('trail_len'))
    if trail_len < 2:
        raise ValueError('trail_len must be at least 2')
    marker_setting = L('path_markers').strip()
    path_markers = _b(marker_setting) if marker_setting else _b(L('rviz'))
    run_dir = L('log_dir') or os.path.expanduser(f'~/swarm_sim_logs/v4_n{n}_seed{seed}')
    cam_h, hfov = float(L('camera_height_m')), float(L('hfov_deg'))
    # The v4 plant is the /clock source (simulated time advances only with physics steps, so host stalls pause the
    # simulation instead of looking like 2 s sensor dropouts). Every other node runs on that clock.
    common = {'drone_ids': ids, 'use_sim_time': True}

    mission_node = Node(package='swarm_integration', executable='v4_executive_node', name='mission', namespace='gcs', output='screen',
             parameters=[{**common, 'tasks': tasks, 'wave_seconds': wave, 'wave_period_s': float(L('wave_period_s')),
                          'circle_radius_m': float(L('circle_radius_m')), 'wave_amplitude_m': float(L('wave_amplitude_m')),
                          'transition_planner': L('transition_planner'),
                          'orbit_period_s': float(L('orbit_period_s')), 'max_seconds': max_s, 'command_delay_s': lead,
                          'camera_height_m': cam_h, 'hfov_deg': hfov, 'report_dir': run_dir,
                          'cbs_debug_hold_s': float(L('cbs_debug_hold_s'))}])

    nodes = [
        Node(package='swarm_integration', executable='v4_plant_node', name='plant', namespace='simulation', output='screen',
             parameters=[{**common, 'use_sim_time': False, 'seed': seed, 'physics_engine': L('physics_engine'),
                          'real_time_factor': float(L('real_time_factor')), 'starts_json': starts, 'faults_json': faults, 'viewer': viewer,
                          'show_paths': _b(L('show_paths')), 'trail_len': trail_len,
                          'vision_pacing': _b(L('vision_pacing')),
                          'vision_max_lag_s': float(L('vision_max_lag_s')),
                          'camera_latency_s': float(L('camera_latency_s')),
                          'link_delay_s': float(L('link_delay_s')), 'link_jitter_s': float(L('link_jitter_s')),
                          'link_loss_prob': float(L('link_loss_prob')),
                          'mass_scale': float(L('mass_scale')), 'hover_rc_bias': float(L('hover_rc_bias')),
                          'motor_tau_scale': float(L('motor_tau_scale')),
                          'wind_x': float(L('wind_x')), 'wind_y': float(L('wind_y')),
                          'baro_report_sigma_m': float(L('baro_report_sigma_m')),
                          'heading_zero': _b(L('heading_zero')),
                          'gust_sd_mps': float(L('gust_sd_mps'))}]),
        Node(package='swarm_integration', executable='v4_rgbd_camera_node', name='camera', namespace='rgbd', output='screen',
             parameters=[{**common, 'seed': seed, 'camera_hz': float(L('camera_hz')), 'camera_height_m': cam_h,
                          'latency_s': float(L('camera_latency_s')),
                          'hfov_deg': hfov, 'render_workers': int(L('render_workers')),
                          'hide_camera': _b(L('hide_camera')), 'faults_json': faults}]),
        Node(package='swarm_integration', executable='v4_perception_node', name='perception', namespace='rgbd', output='screen',
             parameters=[{**common, 'faults_json': faults}]),
        Node(package='swarm_integration', executable='estimator_node', name='estimator', namespace='gcs', output='screen',
             parameters=[{**common, 'command_delay_s': lead, 'v4_mode': True,
                          'filter_type': L('filter_type'), 'ready_max_xy_age_s': 0.25, 'ready_max_z_age_s': 0.25}]),
        mission_node,
        Node(package='swarm_integration', executable='v4_supervisor_node', name='supervisor', namespace='controller', output='screen',
             parameters=[{**common, 'command_delay_s': lead}]),
        # v4 executive builds the controller with flight_ready forced True and no source-age gate: the core's own
        # phase-dependent sigma / packet-age limits (HOLD/LAND accept a coasting estimator) are the gate.
        Node(package='swarm_cascaded_controller', executable='controller_node', name='cascaded_pid', namespace='controller',
             output='screen',
             parameters=[{**common, 'command_delay_s': lead, 'controller_profile': L('controller_profile'),
                          'dob_mode': L('dob_mode'), 'high_dynamics': float(L('wave_period_s')) < 6.0, 'enable_preview': True, 'require_flight_ready': False,
                          'pid_gains_json': ParameterValue(L('pid_gains_json'), value_type=str),
                          'require_source_ages': False, 'max_xy_observation_age_s': 2.5,
                          'max_z_observation_age_s': 2.5, 'max_estimator_age_s': 0.15, 'max_reference_age_s': 0.12,
                          'max_heading_age_s': 0.15, 'hover_rc_preflight_placeholder': 1500.0, 'rc_per_rad': 350.0,
                          'rc_per_mps2_thrust': 75.0, 'fallback_hover_on_block': True,
                          'tick_on_estimate': _b(L('tick_on_estimate')),
                          'compute_deadline_s': float(L('compute_deadline_s'))}]),
        Node(package='swarm_integration', executable='metrics_node', name='metrics', namespace='monitoring', output='screen',
             parameters=[{**common, 'report_dir': run_dir}]),
    ]
    if _b(L('log')):
        cfg = dict(pipeline='v4', drones=n, tasks=tasks, seed=seed, wave_seconds=wave, max_seconds=max_s,
                   faults=faults, starts=starts, hide_camera=_b(L('hide_camera')), camera_hz=float(L('camera_hz')),
                   link_delay_s=float(L('link_delay_s')), link_jitter_s=float(L('link_jitter_s')),
                   link_loss_prob=float(L('link_loss_prob')), simulator='v4_rigid_body', viewer=viewer,
                   command_delay_s=lead)
        cfg['pid_gains'] = json.loads(L('pid_gains_json'))
        cfg['transition_planner'] = L('transition_planner')
        nodes.insert(0, Node(package='swarm_integration', executable='logger_node', name='logger', namespace='monitoring',
                             output='screen', parameters=[{**common, 'run_dir': run_dir,
                                                           'config_json': json.dumps(cfg)}]))
    if _b(L('rviz')):
        from ament_index_python.packages import get_package_share_directory
        rv = os.path.join(get_package_share_directory('swarm_integration'), 'rviz', 'v4_mission.rviz')
        nodes.append(Node(package='rviz2', executable='rviz2', name='rviz2', arguments=['-d', rv], output='log',
                          parameters=[{'use_sim_time': True}]))
    if path_markers:
        nodes.append(Node(package='swarm_integration', executable='v4_path_viz_node', name='path_viz',
                          namespace='monitoring', output='screen',
                          parameters=[{**common, 'trail_len': max(trail_len, 300)}]))
    if _b(L('image_view')):
        nodes.append(Node(package='rqt_image_view', executable='rqt_image_view', name='overlay_view',
                          arguments=['/camera/rgbd/overlay'], output='log'))
    shutdown_handler = RegisterEventHandler(OnProcessExit(
        target_action=mission_node,
        on_exit=[EmitEvent(event=Shutdown(reason='Mission executive finished'))]))
    return [shutdown_handler, *nodes]


def generate_launch_description():
    A = DeclareLaunchArgument
    return LaunchDescription([
        # ~12 Python processes + render workers: one BLAS/OpenMP thread each (OpenBLAS worker threads busy-spin
        # and steal cores from the real-time loops; the matrices here are tiny)
        SetEnvironmentVariable('OPENBLAS_NUM_THREADS', '1'),
        SetEnvironmentVariable('OMP_NUM_THREADS', '1'),
        SetEnvironmentVariable('MKL_NUM_THREADS', '1'),
        A('transition_planner', default_value='existing', choices=['existing', 'cbs']),
        A('cbs_debug_hold_s', default_value='8.0',
          description='seconds to hold and display a rejected CBS candidate before controlled landing'),
        A('physics_engine', default_value='pybullet', choices=['rigid_body', 'pybullet']),
        A('controller_profile', default_value='native', choices=['native', 'baseline_pid']),
        A('dob_mode', default_value='none', choices=['none', 'inner-thrust', 'full', 'ndob-xy', 'hybrid']),
        A('pid_gains_json', default_value='{}', description='Baseline PID gain overrides as a JSON object'),
        A('filter_type', default_value='native', choices=['native', 'kalman', 'hybrid-warmup']),
        A('wave_period_s', default_value='6.0'),
        A('circle_radius_m', default_value='0.0'),
        A('wave_amplitude_m', default_value='0.12'),
        A('orbit_period_s', default_value='18.0'),
        A('drones', default_value='4', description='4..10 drones'),
        A('task', default_value='circle', description='circle | line | both (circle then line) | comma list'),
        A('wave_seconds', default_value='10.0', description='travelling-wave duration per formation'),
        A('seed', default_value='3', description='random ground layout + noise seed (same layout as run.py --seed)'),
        A('starts_json', default_value='', description='explicit ground layout, e.g. "[[-1,-1],[1,-1],[-1,1],[1,1]]"'),
        A('max_seconds', default_value='180.0', description='mission time limit after MISSION_START (then land)'),
        A('faults_json', default_value='', description='v4 fault list, e.g. \'[{"kind":"marker_occlusion","drone":"D2","t0":20,"t1":20.5}]\''),
        A('hide_camera', default_value='false', description='anti-leak test: camera dark, mission must refuse to arm'),
        A('camera_hz', default_value='20.0', description='RGB-D frame rate'),
        A('real_time_factor', default_value='0.5',
          description='requested simulated seconds per wall second (0.05..2.0). With vision_pacing enabled this is an '
                      'upper bound: /clock waits when RGB-D processing approaches its allowed simulated latency'),
        A('camera_latency_s', default_value='0.055',
          description='capture->delivery latency of the simulated camera (v4 SensorTiming: 55 ms); compute time is a '
                      'floor. Measured capture->detection age: /swarm/perception/status capture_to_detection_ms_*'),
        A('vision_pacing', default_value='true',
          description='pause simulated time when RGB-D processing approaches its allowed latency'),
        A('vision_max_lag_s', default_value='0.06',
          description='extra processing allowance beyond camera_latency_s before /clock pauses'),
        A('camera_height_m', default_value='5.01'),
        A('hfov_deg', default_value='100.0'),
        A('render_workers', default_value='4', description='renderer processes (one frame ~60 ms)'),
        # Default simulation-realism profile. These are deliberately visible launch arguments so experiments can
        # override one factor at a time; they are not claimed to be measured Pluto parameters.
        A('link_delay_s', default_value='0.04'), A('link_jitter_s', default_value='0.015'),
        A('link_loss_prob', default_value='0.005'),
        A('mass_scale', default_value='1.03'), A('hover_rc_bias', default_value='10.0'),
        A('motor_tau_scale', default_value='1.10'),
        A('baro_report_sigma_m', default_value='0.06', description='baro 1-sigma reported to the GCS filter'),
        A('heading_zero', default_value='false', description='feed heading 0 like executive.py (yaw not estimated)'),
        A('tick_on_estimate', default_value='true',
          description='controller steps when the estimator batch arrives (v4: estimate->command in one tick)'),
        A('wind_x', default_value='0.28'), A('wind_y', default_value='-0.24'), A('gust_sd_mps', default_value='0.04'),
        A('compute_deadline_s', default_value='0.035', description='controller tick compute deadline'),
        A('gui', default_value='true', description='3-D viewer window'),
        A('viewer', default_value='pybullet', choices=['none', 'pybullet', 'gazebo']),
        A('show_paths', default_value='true',
          description='draw desired and actual trails in the PyBullet viewer'),
        A('trail_len', default_value='150', description='maximum points kept in each live path trail'),
        A('path_markers', default_value='',
          description='publish /swarm/viz/paths; empty enables it automatically with RViz'),
        A('rviz', default_value='false', description='also start RViz with the v4 layout'),
        A('image_view', default_value='false', description='rqt_image_view on the detection overlay'),
        A('log', default_value='true'),
        A('log_dir', default_value='', description='run folder (default ~/swarm_sim_logs/v4_n<N>_seed<S>)'),
        OpaqueFunction(function=_start)])
