# Inter IIT Swarm — v4 (clean workspace)

**SIMULATION ONLY. No hardware bridge, no real arming.** All plant, camera and RC-mapping numbers are PROVISIONAL.

One ROS 2 Jazzy package, `swarm_v4`, containing the whole v4 pipeline:
ground start → overhead RGB-D camera → ArUco + depth perception → GCS fusion → mission executive → independent
supervisor → cascaded PID with safety gate → delayed RC link → 6-DoF plant.

This is a cleaned copy of `InterIIT_Swarm_ROS2_Integrated`. The legacy v3 nodes (`planner_node`, `plant_node`,
`pybullet_plant_node`, `sdf_plant_node`) and `simulation.launch.py` are **not** here; the original workspace still has them.

## Run

```bash
cd ~/ros2_ws/interiit_integrated/InterIIT_Swarm_v4
./run_v4_mission.sh                                   # 4 drones, circle, seed 3, PyBullet window
./run_v4_mission.sh 6 both 10 1 true rviz:=true image_view:=true
./run_v4_mission.sh 4 circle 6 3 false hide_camera:=true   # anti-leak test: must end PREFLIGHT_REJECTED
```

The first run calibrates the camera (~1 min), then caches it in `~/.ros/swarm_v4/`.

## Test (no ROS needed)

```bash
cd ~/ros2_ws/interiit_integrated/InterIIT_Swarm_v4
python3 -m pytest -q -m "not slow"        # 194 fast tests (about 4 min)
python3 -m pytest -q -m slow tests/mission   # 2 full standalone missions (minutes)
```

`pytest.ini` sets `pythonpath`, so tests run straight from the source tree.

## Layout

```
InterIIT_Swarm_v4/
├── run_v4_mission.sh          build + launch helper
├── pytest.ini  requirements*.txt
├── tests/  examples/          unit + mission tests; benches
├── docs/
│   ├── ARCHITECTURE.md        START HERE: nodes, topics, data flow, why
│   ├── V4_INTEGRATION.md      how the pure-Python v4 became ROS nodes
│   ├── v4_reference/          API reference, limitations, changelog
│   └── controller/            controller README + hardware timing notes
└── src/swarm_v4/              the ROS 2 package
    ├── launch/  config/  rviz/  models/
    └── swarm_v4/
        ├── nodes/             ROS wrappers (one file per node)
        ├── controller/        cascaded PID + safety QP + FaultSupervisor   (no ROS except ros_node.py)
        ├── planner/           Hungarian slots, A*, travelling wave          (no ROS)
        ├── state_layer/       fusion filter + RGB-D perception              (no ROS)
        ├── simulation/        6-DoF rigid body, RGB-D camera sim            (no ROS)
        └── mission/           pure-Python reference Mission                 (no ROS)
```

Rule of thumb: **`nodes/` is plumbing (topics, timers, JSON); the algorithms live in the other folders.**
Change algorithms in the library folders, change wiring in `nodes/`.

## Imports

Everything is namespaced under `swarm_v4`, e.g. `from swarm_v4.planner.mission import SwarmPlanner`.

## Starting v5

Because every import is `swarm_v4.*`, a new version can sit next to this one without name clashes:

```bash
cp -r src/swarm_v4 ../InterIIT_Swarm_v5/src/swarm_v5      # then rename inside the copy:
grep -rl swarm_v4 . | xargs sed -i 's/swarm_v4/swarm_v5/g'; mv swarm_v4 swarm_v5   # inner package dir too
```

Keep v4 frozen as the reference; prefer git tags/branches for history and copy only when you need both runnable at once.
