# Four-drone swarm simulation — PyBullet backend

This project adapts the supplied swarm source to use PyBullet for rigid-body
motion while retaining the original planner, FSM, Kalman tracker, Hungarian
association, traveling-wave setpoints, outer-loop PID calculations and
performance metrics.

## Important modelling note

The PyBullet backend is a simplified 48 g quadrotor approximation. It models
gravity, rigid-body attitude, four thrust application points, first-order motor
response, ground contact and drone-to-drone collision geometry. It is **not**
a validated Pluto Nano model or a substitute for hardware-in-the-loop testing.
Motor thrust, inertia, arm length, battery response and controller mapping
must be calibrated against measured airframe data before interpreting results
as real-aircraft performance.

## Windows setup

Use Anaconda Prompt or the terminal where Conda is initialized.

```bat
conda activate dronephysics
conda install -c conda-forge pybullet -y
python -m pip install numpy scipy matplotlib
```

Check imports:

```bat
python -c "import pybullet, numpy, scipy, matplotlib; print('All dependencies OK')"
```

## Run with ROS 2 Nodes (Distributed Architecture)

Source ROS 2 and your workspace:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
```

Launch all nodes together:

```bash
# Launch with PyBullet GUI
ros2 launch pybullet_swarm swarm.launch.py

# Launch in headless mode (no GUI window)
ros2 launch pybullet_swarm swarm.launch.py gui:=false

# Other mission tasks
ros2 launch pybullet_swarm swarm.launch.py task:=circle
ros2 launch pybullet_swarm swarm.launch.py task:=line
```

Or run nodes individually in separate terminals:

```bash
# Terminal 1: PyBullet Physics & WhyCon Camera Sensor
ros2 run pybullet_swarm sim_node

# Terminal 2: Hungarian Matching & Kalman Tracker
ros2 run pybullet_swarm tracker_node

# Terminal 3: Swarm FSM Planner & PID Controller
ros2 run pybullet_swarm planner_node
```

## Run Standalone (Single-Process Direct Execution)

You can still run the original direct single-process launcher:

```bash
python3 run_pybullet_swarm.py --task both --drones 4
```

`--no-gui` runs headless and suppresses the Matplotlib windows too.

## Files

- `swarm_core.py` — the original supplied swarm code, retained as the core.
- `run_pybullet_swarm.py` — PyBullet rigid-body backend and launcher.

## What was preserved

- `SwarmConfig`
- `SwarmTrajectoryPlanner`, including FSM, line/circle assignment,
  minimum-jerk transitions, rotating circular wave and APF separation logic
- `DroneKalmanTrack` and `SwarmTracker`, including Hungarian assignment
- `SimulatedWhyConCamera` and its measurement calibration model
- `SwarmPIDController` outer-loop PID and feedforward calculations
- Original RMS tracking error and minimum separation metrics / plot generation

## What changed

`PlutoDroneSim` was replaced by `PyBulletDroneSim`. The original controller's
RC-like channels are interpreted as desired tilt and collective thrust,
then converted to motor thrust and body torques. This is an interface
adaptation: the original RC gains were tuned for the old custom simulator,
not identified from a real flight controller.
