Shared initial simulation settings:
  - ENU map frame, metres, seconds
  - 30 ms actuator command-lead assumed by GCS, Planner and PID
  - GCS 50 Hz, trajectory references 50 Hz, PID velocity/safety 50 Hz and position 10 Hz
  - plant 100 Hz, camera 30 Hz, synthetic altimeter 20 Hz, heading 50 Hz
  - fixed yaw 0 in toy model (NOT an attitude dynamics simulation)
  - controller.yaml remains the supplied upstream controller configuration
  - all numerical sensor/dynamics parameters are placeholders, not Pluto specifications
