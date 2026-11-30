"""Hardware interface for real Pluto drones (MagisV2 firmware) and a browser-fed overhead webcam.

Everything in this package is ROS-free so it can be unit-tested and bench-tested without a ROS graph:

  config.py           hardware.yaml loader + validation (drone IPs, RC maps, camera, arena, timeouts)
  pluto_msp.py        MSP v1 frames: SET_RAW_RC / SET_COMMAND / requests, stream parser, reply decoders
  rc_map.py           controller RC candidate [roll, pitch, yaw, throttle] -> Pluto channels
  pluto_link.py       one TCP link per drone: RC stream, telemetry polling, arming, dead-man, reconnect
  mock_pluto.py       fake Pluto (TCP server speaking the same MSP subset) for tests and bench runs
  camera_model.py     intrinsics file loading + overhead mount model (+ optional floor-tag extrinsics)
  aruco_detection.py  ArUco detection + square-marker pose, ported from the validated D455f tracker
  mono_perception.py  ArUco -> world position / yaw from ONE RGB camera (marker size gives range)
  web_camera.py       HTTP server: serves the capture page, receives JPEG frames from the browser

The ROS nodes that wrap these live in swarm_v4/nodes: pluto_bridge_node (replaces v4_plant_node) and
hw_vision_node (replaces v4_rgbd_camera_node + v4_perception_node).

Protocol facts were taken from the MagisV2 source (io/serial_msp.cpp, io/rc_controls.cpp, flight/altitudehold.cpp,
command/command.cpp) and Drona's plutocontrol 2.0.0. They are NOT yet validated on a real drone.
"""
