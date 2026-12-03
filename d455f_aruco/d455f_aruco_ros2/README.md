# RealSense D455f + ArUco for ROS 2 Humble and Jazzy

The program calibrates the floor at startup and tracks up to four ArUco markers
on the D455f camera. It publishes floor-relative position and velocity, marker
height, camera depth, floor height, and tracking validity.

## Setup

Extract the ZIP and open a terminal in the extracted `d455f_aruco_ros2` folder.
Build the package with the ROS release installed on that computer. Jazzy's
Ubuntu packages target 24.04 and Humble's target 22.04. [ROS 2 Jazzy installation](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)

On the Jazzy camera computer, run the setup as your regular user. It uses
sudo for system packages and the USB permission rule, so you may be prompted
for your password. It also needs Internet access to the Ubuntu, ROS and Python
package repositories.

```bash
bash setup.sh jazzy
```

On Humble, use `bash setup.sh humble`.

Setup installs the missing system and ROS build packages. It installs the
Python RealSense SDK (`pyrealsense2`), OpenCV, and NumPy in a local virtual
environment, then builds the ROS publisher and message types. It adds a USB
permission rule scoped to the D455f's `8086:0b5c` device ID and reloads the udev
rules. Reconnect the camera afterward. This setup assumes ROS 2 is already
installed and the Ubuntu kernel can stream from the camera using USB/UVC.
For kernel driver installation or troubleshooting, follow the vendor's Linux
instructions. [RealSense Linux setup](https://github.com/realsenseai/librealsense/blob/master/doc/distribution_linux.md)

The USB rule grants access to the active desktop session and to users in the
`video` group. For permission errors in an SSH or headless session without
that group, have an administrator add your account to `video` and log in
again. Use `--skip-system` if the dependencies and USB permissions are
already configured and you only need to rebuild the workspace.

## Publish from the camera computer

Stop any other process using the D455f. Point the fixed camera at the floor,
clear the floor for startup calibration, and run:

```bash
bash run_tracker.sh
```

For the approximately 3 m ceiling setup, use the same long-range detection
and floor search as the camera host:

```bash
bash run_tracker.sh --long-range --floor-height-hint 3
```

On a bandwidth-limited USB link, long-range mode tries 1280×720 colour at 15 FPS with 480×270 depth. The live status shows the selected colour and depth resolutions.

The hint is in metres. The tracker fits the floor height from depth samples.

After calibration, hold one of the included DICT_4X4_50 tags (ID 0–3) in view.
The launcher uses **0.055 m** black squares for all four IDs. Measure your printed black
squares and pass their actual widths in ID order. Keep the white border around
each tag. The floor marker (ID 10) is optional.

```bash
bash run_tracker.sh --marker-sizes .055 .055 .055 .055
```

Add `--headless` to run without the camera window, `--fps 30` to request
30 FPS, or `--output-mode raw` for fresh measurements before Kalman filtering.
The default publishes Kalman XYZ. Without a body mount, XYZ refers to the
marker centre. The [localization guide](ARUCO_LOCALIZATION.md) covers tilted
mount offsets, the fixed reference tag and optional orientation topics.

## Subscribe from a ROS 2 node

In a second terminal in the extracted folder, source the workspace and echo
the full message.

```bash
source ros2/install/setup.bash
ros2 topic echo /d455f/markers --qos-reliability best_effort
```

| Topic | Type | Contents |
|---|---|---|
| `/d455f/markers` | `d455f_aruco_tracker/msg/MarkerArray` | Header, floor height, calibration state and one record per marker. Records contain ID, XYZ, velocity, marker height, axial camera depth, depth samples and validity. |
| `/drone_3/position` | `geometry_msgs/msg/PointStamped` | Fresh accepted XYZ for ID 3. A topic becomes available for each ID when it is first tracked. |

Use a best-effort subscription for both topics. For XYZ only, source your
regular ROS setup, then run the following command with your tag ID:

```bash
ros2 topic echo /drone_3/position --qos-reliability best_effort
```

In the array, check `world_valid` and each marker's `verified` for fresh
floor-relative XYZ, and `depth_confirmed` before using the stereo depth.
Missing numbers are `NaN`. A `PREDICTED` position is an estimate. The standard
position topic stops sending during loss, so use the message timestamp or
the array's validity information when consuming it over time.

Height above the floor and camera depth are both in metres. Height is
measured along floor Z. Depth is measured along the depth camera optical
axis. The floor height is the perpendicular distance from the RGB camera to
the calibrated floor. In automatic mode the floor origin is the camera's
perpendicular projection, X points along the projected camera right axis,
and Z points up.

If the D455f stays connected to the Humble computer, the Jazzy computer can
build just the message types. The camera and its Python dependencies are only
needed on the publishing computer. The following command installs any missing
ROS build packages and builds the message types in the extracted folder:

```bash
bash setup.sh jazzy --messages-only
source ros2/install/setup.bash
ros2 topic echo /d455f/markers --qos-reliability best_effort
```

For a network test, match `ROS_DOMAIN_ID` and `RMW_IMPLEMENTATION` on both computers.
Leave `ROS_LOCALHOST_ONLY` unset and use a network that permits discovery.
If `ROS_AUTOMATIC_DISCOVERY_RANGE` is set on Jazzy, use `SUBNET` for the same
LAN. ROS 2 does not guarantee cross-release communication. If the mixed pair
fails, use the same ROS release on both ends of the live link. A Humble
subscriber in a container is one option if the camera host stays on Humble.
[ROS 2 cross-distribution communication](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Releases.rst#cross-distribution-communications)

The bundled Gazebo mirror is for Garden. The camera publisher and subscriber
commands work independently of Gazebo.

For a Python subscriber example, run `python3 subscribe_markers.py` in a
terminal that has sourced the built workspace.
