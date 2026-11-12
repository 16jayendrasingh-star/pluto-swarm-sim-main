# Pluto Swarm GCS — Standalone State Estimator V3

This is the **pure Python implementation**. It needs **no ROS 2 and no drones**. The ONLY estimation algorithm changed from V1 is height (Z/VZ): the old handwritten direct weighted formula is replaced with a Kalman filter with a learned barometer offset. X/Y, time-aligned sensor replay, per-drone manager, telemetry decoding, covariance and health are retained.

## How to run

From this folder:

```bash
python -m pip install -r requirements.txt
python -m examples.standalone_packet_demo
python -m swarm_state_layer.simulate --drones 4 --duration 5 --publish-hz 50 --camera-delay-ms 8 --baro-delay-ms 300
python -m swarm_state_layer.simulate --drones 10 --duration 5 --publish-hz 50 --camera-delay-ms 8 --baro-delay-ms 300
python -m swarm_state_layer.simulate --drones 4 --duration 6 --publish-hz 50 --dropout-start 2 --dropout-end 4
python -m pytest tests -q
```

Optional ArUco image detection requires `pip install opencv-contrib-python`; WhyCon 3D pose is supplied by an external WhyCon detector. The marker geometry helper (`marker_height.py`) accepts calibrated 3D camera-frame marker positions, camera extrinsics and covariance, converts to map height, then creates a timestamped Packet. Do **not** equate raw camera optical depth with world height.

## Main math

Internal state `[x,y,z,vx,vy,vz,bB]`, published state `[x,y,z,vx,vy,vz]`.

- Camera: `z_cam(tC) = z(tC) + noise`.
- Barometer: `z_baro(tB) = z(tB) + bB(tB) + noise`.
- Prediction: `z_next = z + vz*dt + 0.5*az*dt²`; `vz_next = vz + az*dt`; barometer bias is slow random walk.
- Measurement update at the historical capture timestamp: `K=P*H.T / (H*P*H.T + R)`. NIS gate rejects outliers. Delayed packets trigger rewind/replay, then prediction to requested control time.

**IMPORTANT:** the camera 8ms and barometer 300ms delays are user-provided *provisional test assumptions*, not verified measurements of Pluto hardware. A 30Hz camera still provides new frames roughly every 33ms; reporting at 50Hz does not improve physical sensing latency. Camera calibration, actual capture timestamps, marker IDs, and measured telemetry latency are essential before closed-loop flight. Pluto's MSP altitude packet does not supply a verified hardware-capture timestamp.

## Failsafes

Packet validation, future/stale/duplicate rejection, marker quality gating, NIS outlier rejection, barometer bias estimation, bounded replay history, output covariance and status TRACKING/PREDICTED/DEGRADED/LOST. `LOST` is a status **for an independent safety supervisor**, not a hover/land command. No drone motor commands are included.

## Source

- `filter_core.py`: new state estimator, six-state output and 7th internal baro bias.
- `marker_height.py`: marker optical-frame pose to map height and optional ArUco detect+PnP.
- `simulate.py`: synthetic independent sensor rates, delay, injected barometer bias, camera dropout, 4–10 drones.
- `msp.py`: preserved read-only MSP packet decoding.
- `tests/`: 17 tested cases, one optional synthetic ArUco image test skips without OpenCV.

## What has actually been tested

Python tests and simulated camera/altimeter data, **not actual drones**. Synthetic results: ~2.1cm Z RMSE for both four and ten simulated drones (8ms assumed camera delay, 300ms assumed barometer delay, 8cm injected barometer bias); a 2s camera-dropout test reports DEGRADED/LOST. These figures are not flight accuracy specifications. Full ROS 2 package is supplied separately.


## V3 (final) - raw sensors in, position + velocity out

```bash
python -m pytest tests -q                       # 36 tests
PYTHONPATH=. python examples/fusion_demo.py     # raw MSP bytes + camera detections -> state
PYTHONPATH=. python examples/final_bench.py     # end-to-end bench, ablations, fault tests, timing
```
See `docs/FINAL_DESIGN.md` (interface, safety layers, commissioning checklist, results) and
`docs/Z_FUSION_MATH.md` (derivations).  Top-level API: `swarm_state_layer.SwarmFusion`.

Changes since the first review: ArUco id shape (OpenCV 5), stale-snapshot replay, stale MSP replies;
separate XY/Z process noise -> adaptive process noise with re-acquisition; 11-state filter (baro, WhyCon,
vario and accelerometer biases); vario / raw-IMU channels with innovation-based trust and camera-conflict
protection; start from first measurement; accel hold timeout; cumulative outlier counter; `calibration.py`
(lag, noise, heading offset); `msp.altitude_packets / imu_to_world_accel / accel_packet`; faster hot paths.
All benchmark results are simulation using assumed sensor parameters and a reconstructed firmware altitude loop.
