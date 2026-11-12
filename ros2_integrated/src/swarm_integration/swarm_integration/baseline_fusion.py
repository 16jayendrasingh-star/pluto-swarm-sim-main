"""Baseline Kalman/hybrid filters behind the integrated estimator's sensor-only interface."""
import math
from types import SimpleNamespace
import numpy as np
from swarm_cascaded_controller.baseline.state_filter import KalmanStateFilter, HybridWarmupFilter
from swarm_state_layer.fusion import FusedState


class BaselineFusion:
    def __init__(self, ids, mode, smoothing_alpha=0.85):
        if mode not in ('kalman', 'hybrid-warmup'):
            raise ValueError('Supported baseline filters are kalman and hybrid-warmup')
        self.mode = mode
        self.alpha = smoothing_alpha
        self.filters = {}
        self.camera = {}
        self.baro = {}
        self.accel = {}
        self.last_tick = {}
        self.last_camera = {}
        self.last_baro = {}
        self.first = {}
        self.smoothed = {}
        self.sequence = 0
        self.swarm = self

    def _next(self):
        self.sequence += 1
        return self.sequence

    def add_camera_detection(self, drone, *, t_capture, t_receive, point_map_m, sigma_m,
                             marker_type, now, quality=1.0):
        point = np.asarray(point_map_m, dtype=float)
        if not np.all(np.isfinite(point)) or t_capture > now + 0.02:
            return False
        if drone in self.camera and t_capture <= self.camera[drone][0]:
            return False
        previous = self.smoothed.get(drone)
        self.smoothed[drone] = point.copy() if previous is None else self.alpha * point + (1-self.alpha) * previous
        self.camera[drone] = (t_capture, self.smoothed[drone].copy(), np.asarray(sigma_m))
        return True

    def add(self, drone, packet, now):
        # Same Packet contract as the native sensor adapter, with capture stamps.
        if packet.channel == 'baro':
            self.baro[drone] = (packet.t_sample, float(packet.xyz[2]))

    def add_baro(self, drone, capture_time, height):
        self.baro[drone] = (capture_time, height)

    def add_acceleration(self, drone, capture_time, acceleration):
        if np.all(np.isfinite(acceleration)):
            self.accel[drone] = (capture_time, np.asarray(acceleration))

    def get_state(self, drone, now, command_delay_s=0.0):
        capture, point, sigma = self.camera[drone]
        if drone not in self.filters:
            cls = KalmanStateFilter if self.mode == 'kalman' else HybridWarmupFilter
            kwargs = dict(dt=0.02, latency_s=0.055, sigma_a=0.15, sigma_p_xy=float(max(sigma[:2])), vision_sigma_z=float(sigma[2]), replay_altitude_updates=True)
            if self.mode == 'hybrid-warmup':
                kwargs.update(warmup_s=0.5, use_baro=True)
            filter_ = cls(**kwargs)
            filter_.reset(point)
            kalman = filter_ if self.mode == 'kalman' else filter_.kalman
            # Residual model uncertainty around the measured 0.10 m/s² IMU
            # input, including headroom for residual bias and quantization.
            kalman.kf_z.Q *= (0.15 / 0.8)**2
            self.filters[drone] = filter_
            self.first[drone] = now
            self.last_tick[drone] = now
        filter_ = self.filters[drone]
        elapsed = now - self.last_tick[drone]
        relative_time = now - self.first[drone]
        acceleration_time, acceleration = self.accel.get(drone, (-math.inf, np.zeros(3)))
        if now - acceleration_time > 0.1:
            acceleration = np.zeros(3)
        # Fixed 50 Hz updates on the plant's simulated clock. Stalls pause /clock.
        steps = max(0, math.floor((elapsed + 1e-6) / 0.02))
        for step in range(steps):
            filter_.predict(imu_accel=acceleration,
                            sim_time=self.last_tick[drone]-self.first[drone]+(step+1)*0.02)
        self.last_tick[drone] += steps * 0.02
        fresh = capture > self.last_camera.get(drone, -math.inf)
        baro_time, baro = self.baro.get(drone, (-math.inf, None))
        fresh_baro = baro_time > self.last_baro.get(drone, -math.inf)
        update_time = relative_time
        filter_.update(point if fresh else None, is_valid=fresh, sim_time=update_time,
                       baro_z=baro if fresh_baro else None, baro_measurement_time=baro_time-self.first[drone] if fresh_baro else None,
                       vision_measurement_time=capture-self.first[drone], vision_sigma_z=float(sigma[2]), replay_altitude_updates=True)
        self.last_camera[drone] = capture
        if fresh_baro:
            self.last_baro[drone] = baro_time
        position, velocity = filter_.get_state()
        kalman = filter_ if self.mode == 'kalman' else filter_.kalman
        covariance = np.zeros((6, 6))
        covariance[np.ix_([0,1,3,4], [0,1,3,4])] = kalman.kf_xy.P
        covariance[np.ix_([2,5], [2,5])] = kalman.kf_z.P
        if self.mode == 'hybrid-warmup' and relative_time < 0.5:
            covariance = np.eye(6) * 0.01
        horizon = max(0.0, now-self.last_tick[drone]) + command_delay_s
        advance = np.eye(6)
        advance[:3, 3:] = np.eye(3) * horizon
        input_matrix = np.vstack((np.eye(3)*0.5*horizon**2, np.eye(3)*horizon))
        covariance = advance @ covariance @ advance.T + 0.15**2 * input_matrix @ input_matrix.T
        position = position + horizon*velocity + 0.5*horizon**2*acceleration
        velocity = velocity + horizon*acceleration
        ages = {'xy': max(0., now-capture), 'cam1': max(0., now-capture),
                'baro': max(0., now-baro_time)}
        status = 'TRACKING' if ages['xy'] <= 0.25 else ('PREDICTED' if ages['xy'] <= 1.0 else 'LOST')
        std = np.sqrt(np.maximum(np.diag(covariance), 0.0))
        raw = SimpleNamespace(freshness=ages, control_time=now+command_delay_s,
                              rejected={}, health={}, baro_bias_m=0., compute_latency_ms=0.)
        return FusedState(drone, now, position, velocity, std[:3], std[3:], covariance, status, {}, raw)
