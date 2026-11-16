"""v4 mission on REAL Pluto drones with a browser-fed overhead webcam.

  browser (webcam) ──HTTP JPEG──> hw_vision_node ──detections──> estimator_node(v4) ──estimated_state──┐
  Pluto drones <──MSP/TCP──> pluto_bridge_node ──baro / imu_heading / telemetry──────────────┘         v
        ^ rc_candidates (controller + supervisor)                                  v4_executive_node (mission)
  controller_node <──desired_trajectory / formation_status── v4_supervisor_node <──mission_trajectory──┘

The estimator, executive, supervisor and controller are the SAME nodes the simulation uses; only the two ends
(plant -> pluto_bridge_node, camera + perception -> hw_vision_node) are replaced. Every node runs on the system
clock (use_sim_time false).

Everything site specific comes from ONE file: hardware_config:=/path/hardware.yaml (drone IPs, camera calibration,
arena, RC maps). The launch refuses to start while that file is incomplete and lists every missing value.

  dry_run:=true (DEFAULT)   the drones are never armed and no stick commands are sent; the rest runs for real
  dry_run:=false            arm commands and RC are sent to the drones
  skip_calibration:=true    run without a camera calibration file (nominal lens; TEST USE, positions biased)
  drones:=D1                fly only the first drones of the config (D1, or D1,D2 ...; empty = all listed).
                            Preflight requires EVERY flown drone, so one drone on the floor needs drones:=D1.
"""
import json
import math
import os
import time

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node

from swarm_v4.run_options import parse_bool
from swarm_v4.swarm_size import check_drone_count


def _hardware_params_file():
    """config/drone_params_hardware.yaml next to the hardware config: source tree first, then the install."""
    here = os.path.dirname(os.path.abspath(__file__))
    candidates = [os.path.normpath(os.path.join(here, '..', 'config', 'drone_params_hardware.yaml'))]
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(os.path.join(get_package_share_directory('swarm_v4'), 'config',
                                       'drone_params_hardware.yaml'))
    except Exception:
        pass
    for c in candidates:
        if os.path.isfile(c):
            return c
    raise FileNotFoundError('drone_params_hardware.yaml not found; pass params_file:=/path')


def _start(context):
    from swarm_v4.hardware import camera_model as CM
    from swarm_v4.hardware.config import load_hardware_config
    from swarm_v4.params import load_params

    from swarm_v4.hardware.config import DRONES_ENV, SKIP_CALIBRATION_ENV, selected_drones

    L = lambda k: LaunchConfiguration(k).perform(context)
    dry_run = parse_bool(L('dry_run'))
    skip_cal = parse_bool(L('skip_calibration'))
    selection = ','.join(selected_drones(L('drones')))
    # same pattern as skip_calibration: this process and every node load the config with the same selection
    os.environ[DRONES_ENV] = selection
    pre = [SetEnvironmentVariable(DRONES_ENV, selection)]
    if skip_cal:
        # this process loads the config below; the nodes load it again, so they get the switch through their env
        os.environ[SKIP_CALIBRATION_ENV] = '1'
        pre.append(SetEnvironmentVariable(SKIP_CALIBRATION_ENV, '1'))
    cfg = load_hardware_config(L('hardware_config').strip(), require_complete=True)     # raises with every problem
    if cfg.get('_calibration_bypassed'):
        pre.append(LogInfo(msg='*** CAMERA CALIBRATION BYPASSED (skip_calibration): nominal '
                               f'{cfg["camera"]["nominal_hfov_deg"]} deg lens, no distortion; depth = marker-size '
                               'range + barometer. Positions are biased, worst near the image edges. TEST USE ONLY ***'))
    config_path = cfg['_path']
    ids = list(cfg['drones'])
    check_drone_count(len(ids), 'hardware config drones')
    task = L('task').strip().lower()
    tasks = ['circle', 'line'] if task == 'both' else [t.strip() for t in task.split(',') if t.strip()]
    if not tasks or any(t not in ('circle', 'line') for t in tasks):
        raise ValueError('task must be circle, line, both, or a comma list such as line,circle')
    lead = float(L('command_delay_s'))
    estimator_choice = L('estimator').strip().lower()
    if estimator_choice not in ('rgb', 'legacy'):
        raise ValueError(f"estimator must be 'rgb' or 'legacy' (got {estimator_choice!r})")
    use_rgb_estimator = estimator_choice == 'rgb'
    params_file = load_params(L('params_file').strip() or _hardware_params_file()).get('_path', '')
    run_dir = L('log_dir') or os.path.expanduser('~/swarm_hw_logs/' + ('dry_' if dry_run else 'live_')
                                                + time.strftime('%Y%m%d_%H%M%S'))

    # what the planner needs to know about the camera: height, field of view, image shape, marker size
    cam = cfg['camera']
    width, height = int(cam['request_width']), int(cam['request_height'])
    if cam['calibration_file']:
        intr = CM.scale_intrinsics(CM.load_intrinsics(cam['calibration_file']), width, height)
    else:
        intr = CM.nominal_intrinsics(width, height, float(cam['nominal_hfov_deg']))
    hfov = CM.hfov_deg(intr)
    yaw = abs(float(cam['mount_yaw_deg'])) % 180.0
    if 45.0 < yaw < 135.0:                       # camera turned a quarter: the long image side lies along world y
        hfov = math.degrees(2 * math.atan(height / (2 * intr.fx)))
        width, height = height, width

    common = {'drone_ids': ids, 'use_sim_time': False}
    hw = {'hardware_config': config_path, 'require_complete': True}
    nodes = [
        *pre,
        LogInfo(msg=f'HARDWARE mission: {len(ids)} drones {ids}, config {config_path}, params {params_file}, '
                    f'logs {run_dir}' + (f' (selected with drones:={selection})' if selection else '')),
        LogInfo(msg='DRY RUN: drones will NOT be armed (dry_run:=false to fly)' if dry_run else
                    '*** LIVE: drones WILL be armed and flown ***'),
        Node(package='swarm_v4', executable='pluto_bridge_node', name='swarm_pluto_bridge', output='screen',
             parameters=[{**common, **hw, 'dry_run': dry_run}]),
        Node(package='swarm_v4', executable='hw_vision_node', name='swarm_hw_vision', output='screen',
             parameters=[{**common, **hw, 'rgb_rays': use_rgb_estimator}]),
        # the "clock sync" exchange measures the radio link here: the bridge answers a probe only after a real
        # MSP round trip with that drone (drones have no clock of their own on this link, offset = 0)
        Node(package='swarm_v4', executable='clock_sync_node', name='swarm_clock_sync', output='screen',
             parameters=[{**common, 'clock_resolution_s': 0.0, 'max_round_trip_s': float(L('max_link_round_trip_s')),
                          'max_uncertainty_s': float(L('max_link_round_trip_s')) / 2.0}]),
        # estimator:=rgb (default) = ray + marker-size range + barometer estimator built for a monocular webcam
        # (docs/RGB_ESTIMATOR.md); estimator:=legacy = the original estimator fed with a back-projected 3-D point.
        *([Node(package='swarm_v4', executable='rgb_estimator_node', name='swarm_gcs_rgb', output='screen',
                parameters=[{**common, 'command_delay_s': lead, 'ready_max_xy_age_s': 0.35, 'ready_max_z_age_s': 0.35,
                             'marker_lift_m': float(cfg['marker']['height_above_com_m'])}])]
          if use_rgb_estimator else
          [Node(package='swarm_v4', executable='estimator_node', name='swarm_gcs_v4', output='screen',
                parameters=[{**common, 'command_delay_s': lead, 'v4_mode': True,
                             'ready_max_xy_age_s': 0.35, 'ready_max_z_age_s': 0.35}])]),
        Node(package='swarm_v4', executable='v4_executive_node', name='swarm_v4_executive', output='screen',
             parameters=[{**common, 'tasks': tasks, 'wave_seconds': float(L('wave_seconds')),
                          'max_seconds': float(L('max_seconds')), 'command_delay_s': lead,
                          'camera_height_m': float(cam['mount_height_m']), 'hfov_deg': float(hfov),
                          'image_width': width, 'image_height': height,
                          'marker_side_m': float(cfg['marker']['size_m']),
                          'min_start_sep_m': float(cfg['mission']['min_start_sep_m']),
                          'preflight_max_sigma_m': float(L('preflight_max_sigma_m')),
                          'preflight_ground_tol_m': float(L('preflight_ground_tol_m')),
                          'preflight_timeout_s': float(L('preflight_timeout_s')),
                          'autostart': parse_bool(L('autostart')), 'report_dir': run_dir,
                          'params_file': params_file}]),
        Node(package='swarm_v4', executable='v4_supervisor_node', name='swarm_v4_supervisor', output='screen',
             parameters=[{**common, 'command_delay_s': lead, 'params_file': params_file,
                          'hover_rc': float(cfg['rc']['throttle']['center_in']),
                          'rc_per_rad': float(L('rc_per_rad')), 'rc_per_mps2': float(L('rc_per_mps2_thrust'))}]),
        Node(package='swarm_v4', executable='controller_node', name='swarm_cascaded_controller', output='screen',
             parameters=[{**common, 'command_delay_s': lead, 'enable_preview': True, 'require_flight_ready': False,
                          'require_source_ages': False, 'max_xy_observation_age_s': 2.5,
                          'max_z_observation_age_s': 2.5, 'max_estimator_age_s': 0.15, 'max_reference_age_s': 0.12,
                          'max_heading_age_s': 0.15, 'max_sigma_m': float(L('controller_max_sigma_m')),
                          'hover_rc_preflight_placeholder': float(cfg['rc']['throttle']['center_in']),
                          'rc_per_rad': float(L('rc_per_rad')), 'rc_per_mps2_thrust': float(L('rc_per_mps2_thrust')),
                          'fallback_hover_on_block': True, 'params_file': params_file,
                          'tick_on_estimate': True, 'compute_deadline_s': 0.035}]),
    ]
    if parse_bool(L('log')):
        nodes.append(Node(package='swarm_v4', executable='hw_recorder_node', name='swarm_hw_recorder',
                          output='screen', parameters=[{**common, 'run_dir': run_dir, 'config_json': json.dumps(
                              {'dry_run': dry_run, 'tasks': tasks, 'hardware_config': config_path,
                               'params_file': params_file, 'command_delay_s': lead})}]))
    if parse_bool(L('rviz')):
        from ament_index_python.packages import get_package_share_directory
        rv = os.path.join(get_package_share_directory('swarm_v4'), 'rviz', 'v4_mission.rviz')
        nodes.append(Node(package='swarm_v4', executable='v4_path_viz_node', name='swarm_v4_path_viz', output='screen',
                          parameters=[{**common, 'trail_len': 300}]))
        nodes.append(Node(package='rviz2', executable='rviz2', name='rviz2', arguments=['-d', rv], output='log'))
    return nodes


def generate_launch_description():
    A = DeclareLaunchArgument
    return LaunchDescription([
        SetEnvironmentVariable('OPENBLAS_NUM_THREADS', '1'),
        SetEnvironmentVariable('OMP_NUM_THREADS', '1'),
        SetEnvironmentVariable('MKL_NUM_THREADS', '1'),
        A('hardware_config', default_value='',
          description='hardware.yaml (drone IPs, camera, arena, RC maps). Empty = env SWARM_HARDWARE_CONFIG, then '
                      'the packaged config/hardware.yaml'),
        A('estimator', default_value='rgb', choices=['rgb', 'legacy'],
          description='rgb = RGB-only estimator (pixel ray + marker-size range + barometer); legacy = original estimator'),
        A('dry_run', default_value='true',
          description='true = never arm, never send stick commands (everything else runs). false = FLY'),
        A('skip_calibration', default_value=EnvironmentVariable('SWARM_SKIP_CAMERA_CALIBRATION', default_value='false'),
          description='true = run without camera.calibration_file: nominal lens model, depth from marker size + '
                      'barometer (positions biased; TEST USE). A calibration file that is set is still used. '
                      'Default: env SWARM_SKIP_CAMERA_CALIBRATION, else false'),
        A('drones', default_value=EnvironmentVariable('SWARM_HARDWARE_DRONES', default_value=''),
          description='fly only these drones of the hardware config, consecutive comma list (D1 = one drone, '
                      'D1,D2 = two). Empty = every listed drone. Default: env SWARM_HARDWARE_DRONES'),
        A('task', default_value='circle', description='circle | line | both | comma list'),
        A('wave_seconds', default_value='10.0', description='travelling-wave duration per formation'),
        A('max_seconds', default_value='120.0', description='mission time limit after MISSION_START (then land)'),
        A('params_file', default_value='',
          description='drone / mission parameter YAML. Empty = config/drone_params_hardware.yaml (small arena)'),
        A('autostart', default_value='true', description='start the mission as soon as every component is ready'),
        A('command_delay_s', default_value='0.06',
          description='assumed controller -> actuator delay the estimator predicts ahead by (MEASURE on the link)'),
        A('max_link_round_trip_s', default_value='0.15',
          description='a drone whose MSP round trips are slower than this is not considered synchronised'),
        A('preflight_max_sigma_m', default_value='0.06',
          description='preflight: every drone must be localised better than this (webcam: 0.06, RGB-D sim: 0.025)'),
        A('preflight_ground_tol_m', default_value='0.15',
          description='preflight: estimated height must be within this of the floor'),
        A('preflight_timeout_s', default_value='8.0', description='preflight marker discovery window'),
        A('controller_max_sigma_m', default_value='0.06',
          description='controller refuses to fly a drone localised worse than this (webcam range-from-marker-size gives '
                      'about 0.04-0.05 m; the RGB-D simulation uses 0.03)'),
        A('rc_per_rad', default_value='350.0', description='UNCALIBRATED: RC counts per radian of commanded tilt'),
        A('rc_per_mps2_thrust', default_value='75.0',
          description='UNCALIBRATED: controller throttle counts per m/s^2 (see rc.throttle in hardware.yaml)'),
        A('log', default_value='true', description='record the run to <log_dir>/record.jsonl'),
        A('log_dir', default_value='', description='run folder (default ~/swarm_hw_logs/<dry|live>_<time>)'),
        A('rviz', default_value='false'),
        OpaqueFunction(function=_start)])
