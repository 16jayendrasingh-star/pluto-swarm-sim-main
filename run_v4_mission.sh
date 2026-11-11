#!/usr/bin/env bash
# Inter IIT Swarm -- v4 full mission in ROS 2 (ground start, RGB-D perception, supervisor, landing).
#
# USAGE
#   ./run_v4_mission.sh [FLAGS] [launch args as key:=value ...]
#
# FLAGS (all optional)
#   -n, --drones N       number of drones, 1..10                         (default 4)
#       --task T         circle | line | both | comma list e.g. line,circle   (default circle)
#       --wave S         seconds of travelling wave per formation        (default 10)
#       --seed N         ground layout + noise seed                      (default 3)
#       --speed X        simulation speed: 0.5x, 1x, 1.5x, 2x ...  (0.05x..2x)   (default 0.5x)
#       --gui | --no-gui 3-D PyBullet window on/off                      (default on)
#       --paths | --no-paths   draw desired path (dark line + ball) and actual path (bright line) per drone
#                                                                       (default on, PyBullet window)
#       --trail N        path segments kept per trail                    (default 150)
#       --rviz           also open RViz (shows /swarm/viz/paths: desired vs actual)
#       --image-view     also open rqt_image_view on the detection overlay
#       --faults JSON    fault list, e.g. '[{"kind":"phase_offset","drone":"D3","degrees":90,"t0":28}]'
#   -h, --help           this text
# Anything written as key:=value is passed straight to the launch file (see launch/v4_mission.launch.py), e.g.
#   hide_camera:=true  link_loss_prob:=0.1  wind_x:=0.5  real_time_factor:=0.5
#
# EXAMPLES
#   ./run_v4_mission.sh                                     # 4 drones, circle, window, 0.5x
#   ./run_v4_mission.sh --drones 1                          # a single drone
#   ./run_v4_mission.sh -n 10 --task both --speed 1x        # ten drones, circle then line, real time
#   ./run_v4_mission.sh --drones 6 --speed 2x --rviz        # fast, plus RViz paths
#   ./run_v4_mission.sh --no-gui --no-paths -n 3 --wave 6   # headless
#   ./run_v4_mission.sh -n 4 hide_camera:=true              # anti-leak test -> PREFLIGHT_REJECTED
# The old positional form still works: ./run_v4_mission.sh DRONES TASK WAVE SEED GUI [key:=value ...]
#
# NOTE ON SPEED: the python RGB-D renderer + vision cost roughly 60-100 ms of wall time per frame. At 1x or 2x the
# machine may not keep up; simulated time then advances more slowly than requested (the plant logs a warning and
# reports achieved_real_time_factor in /swarm/plant_status). Vision latency in simulated time grows with speed.
set -e

DRONES=4; TASK=circle; WAVE=10.0; SEED=3; GUI=true; SPEED=""; PATHS=""; TRAIL=""; RVIZ=""; IMGV=""; FAULTS=""
EXTRA=()

usage() { sed -n '2,/^set -e/p' "${BASH_SOURCE[0]}" | sed '$d' | sed 's/^# \{0,1\}//'; }
die() { echo "error: $*" >&2; echo "run with --help for usage" >&2; exit 2; }
need() { [ $# -ge 2 ] || die "$1 needs a value"; }

if [ $# -gt 0 ] && [[ "$1" =~ ^[0-9]+$ ]]; then
  # legacy positional form: DRONES TASK WAVE SEED GUI [key:=value ...]
  DRONES=${1:-4}; TASK=${2:-circle}; WAVE=${3:-10.0}; SEED=${4:-3}; GUI=${5:-true}
  shift $(( $# < 5 ? $# : 5 )) || true
  EXTRA=("$@")
else
  while [ $# -gt 0 ]; do
    case "$1" in
      -h|--help) usage; exit 0;;
      -n|--drones) need "$@"; DRONES="$2"; shift 2;;
      --task) need "$@"; TASK="$2"; shift 2;;
      --wave) need "$@"; WAVE="$2"; shift 2;;
      --seed) need "$@"; SEED="$2"; shift 2;;
      --speed) need "$@"; SPEED="$2"; shift 2;;
      --gui) GUI=true; shift;;
      --no-gui) GUI=false; shift;;
      --paths) PATHS=true; shift;;
      --no-paths) PATHS=false; shift;;
      --trail) need "$@"; TRAIL="$2"; shift 2;;
      --rviz) RVIZ=true; shift;;
      --image-view) IMGV=true; shift;;
      --faults) need "$@"; FAULTS="$2"; shift 2;;
      *:=*) EXTRA+=("$1"); shift;;
      *) die "unknown option '$1'";;
    esac
  done
fi

# fail fast, before the (slow) build
[[ "$DRONES" =~ ^[0-9]+$ ]] && [ "$DRONES" -ge 1 ] && [ "$DRONES" -le 10 ] || die "--drones must be an integer 1..10 (got '$DRONES')"
[ -z "$SPEED" ] || [[ "$SPEED" =~ ^[0-9]*\.?[0-9]+[xX]?$ ]] || die "--speed must look like 0.5x, 1x, 2x or 1.5 (got '$SPEED')"
[ -z "$SPEED" ] || awk -v s="${SPEED%[xX]}" 'BEGIN{exit !(s>=0.05 && s<=2.0)}' || die "--speed must be between 0.05x and 2x (got '$SPEED')"
[ -z "$TRAIL" ] || [[ "$TRAIL" =~ ^[0-9]+$ ]] || die "--trail must be an integer (got '$TRAIL')"

LAUNCH_ARGS=()
[ -n "$SPEED" ]  && LAUNCH_ARGS+=("speed:=$SPEED")
[ -n "$PATHS" ]  && LAUNCH_ARGS+=("show_paths:=$PATHS")
[ -n "$TRAIL" ]  && LAUNCH_ARGS+=("trail_len:=$TRAIL")
[ -n "$RVIZ" ]   && LAUNCH_ARGS+=("rviz:=$RVIZ")
[ -n "$IMGV" ]   && LAUNCH_ARGS+=("image_view:=$IMGV")
[ -n "$FAULTS" ] && LAUNCH_ARGS+=("faults_json:=$FAULTS")

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ -f /opt/ros/jazzy/setup.bash ]; then source /opt/ros/jazzy/setup.bash
else echo "ROS 2 Jazzy not found at /opt/ros/jazzy"; exit 1; fi

echo "Building workspace..."
(cd "$SCRIPT_DIR" && colcon build --symlink-install 2>&1 | tail -3)
source "$SCRIPT_DIR/install/setup.bash"

NODES="v4_plant_node|v4_rgbd_camera_node|v4_perception_node|v4_executive_node|v4_supervisor_node|v4_path_viz_node|estimator_node|controller_node|metrics_node|logger_node"
pkill -9 -f "$NODES" 2>/dev/null || true
sleep 0.3
rm -f /dev/shm/fastrtps* /dev/shm/sem.fastrtps* 2>/dev/null || true
trap 'pkill -P $$ 2>/dev/null || true; pkill -9 -f "$NODES" 2>/dev/null || true; pkill -9 -f "v4_render_worker|multiprocessing.spawn" 2>/dev/null || true' EXIT INT TERM

RUN_ID="v4_$(date +%Y%m%d_%H%M%S)_${DRONES}drones_${TASK}_seed${SEED}"
RUN_DIR="${LOG_DIR:-$SCRIPT_DIR/sim_logs/$RUN_ID}"
mkdir -p "$RUN_DIR"
echo "=========================================================="
echo " v4 mission  drones=$DRONES task=$TASK wave=${WAVE}s seed=$SEED gui=$GUI speed=${SPEED:-default}"
echo " run folder: $RUN_DIR"
echo " first start calibrates the RGB-D camera (~1 min, then cached in ~/.ros/swarm_v4)"
if [ "$GUI" = true ] && [ "${PATHS:-true}" = true ]; then
echo " window legend: bright line = where each drone ACTUALLY went | dark line = DESIRED path | dark ball = target now"
fi
echo "=========================================================="
ros2 launch swarm_v4 v4_mission.launch.py drones:="$DRONES" task:="$TASK" wave_seconds:="$WAVE" \
    seed:="$SEED" gui:="$GUI" log_dir:="$RUN_DIR" "${LAUNCH_ARGS[@]}" "${EXTRA[@]}" 2>&1 | tee "$RUN_DIR/console.log"
