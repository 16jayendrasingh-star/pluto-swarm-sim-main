"""Top-level API: RAW sensor data in  ->  position + velocity out (for the cascaded PID).

Inputs (all optional except at least one camera stream):
  * camera detections     add_camera_detection()   marker pose/point in camera frame + capture time
  * raw MSP reply frames  add_msp_frame()          MSP_ALTITUDE (109), MSP_ATTITUDE (108), MSP_RAW_IMU (102)
Output:
  * get_state() -> FusedState: x,y,z, vx,vy,vz (+ sigmas, covariance, status, sensor health)

Independence / safety design: the camera is the absolute reference.  Every onboard (IMU-derived) channel
-- altitude+vario, raw accelerometer -- is bias-calibrated against the camera online and is automatically
down-weighted or switched off when it disagrees with the camera, so the estimate degrades toward
camera-only instead of following a bad IMU.

WHAT THIS FILE DOES:
  The friendly top-level API of the estimator. You give it RAW inputs - camera marker detections and
  raw MSP reply bytes from the drone - and it gives back position + velocity (FusedState) for each drone.

HOW IT WORKS:
  - add_camera_detection(): converts a marker point (camera frame + 4x4 transform, or map frame) into
    cam1/cam2 height packets and an XY packet, then feeds the filter in filter_core.py.
  - add_msp_frame(): decodes an MSP frame (altitude / attitude / raw IMU) via msp.py and feeds baro, vario or
    accelerometer packets. Accelerometer data needs a fresh attitude first to be rotated into the world frame.
  - get_state()/get_all(): ask the filter for the estimate at a given time and wrap it in FusedState
    (position, velocity, 1-sigma, covariance, status, health).
"""

import math
from dataclasses import dataclass
from typing import Optional
import numpy as np
from .filter_core import SwarmEstimator, Config, Packet, State
from . import msp as _msp

CMD_RAW_IMU, CMD_ATTITUDE, CMD_ALTITUDE = 102, 108, 109


@dataclass
class FusedState:
    drone_id: str
    time: float
    position: np.ndarray  # [x, y, z]  (m, map frame) at control_time
    velocity: np.ndarray  # [vx, vy, vz] (m/s)
    pos_sigma: np.ndarray  # 1-sigma per axis
    vel_sigma: np.ndarray
    covariance: np.ndarray  # 6x6
    status: str  # TRACKING / PREDICTED / DEGRADED / LOST
    health: dict
    raw: State

    # Flat dict (x,y,z,vx,vy,vz,status) for logging / JSON.
    def as_dict(self):
        return dict(
            id=self.drone_id,
            t=self.time,
            x=float(self.position[0]),
            y=float(self.position[1]),
            z=float(self.position[2]),
            vx=float(self.velocity[0]),
            vy=float(self.velocity[1]),
            vz=float(self.velocity[2]),
            status=self.status,
        )


class SwarmFusion:
    def __init__(
        self,
        drone_ids=(),
        cfg: Optional[Config] = None,
        *,
        baro_lag_s=0.10,
        baro_sigma_m=0.05,
        use_altitude=True,
        use_vario=True,
        vario_sigma_mps=0.10,
        use_imu_accel=False,
        imu_lag_s=0.05,
        yaw_offset_rad=0.0,
        imu_mirrored=False,
        imu_sigma_mps2=0.3,
        xy_from=('aruco', 'whycon'),
        whycon_weight=0.5,
    ):
        self.cfg = cfg or Config()
        if whycon_weight > 0:
            self.cfg.weights['cam2'] = whycon_weight
        self.swarm = SwarmEstimator(self.cfg)
        self.p = dict(
            baro_lag=baro_lag_s,
            baro_sigma=baro_sigma_m,
            use_altitude=use_altitude,
            use_vario=use_vario,
            vario_sigma=vario_sigma_mps,
            use_imu=use_imu_accel,
            imu_lag=imu_lag_s,
            yaw=yaw_offset_rad,
            mirror=imu_mirrored,
            imu_sigma=imu_sigma_mps2,
            xy_from=tuple(xy_from),
        )
        self._seq = 0
        self._att = {}  # drone -> (roll, pitch, heading, t_recv)
        for d in drone_ids:
            self.register(d)

    # -- management -------------------------------------------------------------------------
    def register(self, drone_id):
        self.swarm.register(drone_id)

    # Remove a drone and its cached attitude.
    def unregister(self, drone_id):
        self.swarm.unregister(drone_id)
        self._att.pop(drone_id, None)

    def _next(self):
        self._seq += 1
        return self._seq

    # Send a list of packets to one drone; True if any was accepted.
    def _feed(self, drone_id, packets, now):
        ok = False
        for pk in packets:
            ok = self.swarm.add(drone_id, pk, now) or ok
        return ok

    # -- camera -------------------------------------------------------------------------------
    def add_camera_detection(
        self,
        drone_id,
        *,
        t_capture,
        t_receive,
        point_cam_m=None,
        T_map_cam=None,
        point_map_m=None,
        sigma_m=(0.02, 0.02, 0.03),
        marker_type='aruco',
        quality=1.0,
        now=None,
    ):
        """Marker position of the drone centre.  Give either point_cam_m + 4x4 T_map_cam, or point_map_m.

        marker_type 'aruco' -> reference height stream (cam1); 'whycon' -> secondary stream (cam2) whose
        offset relative to ArUco is estimated online.  sigma_m is the 1-sigma in the same frame as the point
        (rotated into the map frame if point_cam_m is used).
        """
        now = t_receive if now is None else now
        if point_map_m is None:
            T = np.asarray(T_map_cam, float)
            R = T[:3, :3]
            pm = R @ np.asarray(point_cam_m, float) + T[:3, 3]
            cov = R @ np.diag(np.asarray(sigma_m, float) ** 2) @ R.T
            sg = tuple(float(math.sqrt(max(cov[i, i], 1e-8))) for i in range(3))
        else:
            pm = np.asarray(point_map_m, float)
            sg = tuple(float(v) for v in sigma_m)
        ch = 'cam1' if marker_type != 'whycon' else 'cam2'
        pk = [
            Packet(
                ch,
                t_capture,
                t_receive,
                (math.nan, math.nan, float(pm[2])),
                (sg[0], sg[1], sg[2]),
                seq=self._next(),
                quality=quality,
                marker_type=marker_type,
            )
        ]
        if marker_type in self.p['xy_from']:
            pk.append(
                Packet(
                    'xy',
                    t_capture,
                    t_receive,
                    (float(pm[0]), float(pm[1]), math.nan),
                    (sg[0], sg[1], sg[2]),
                    seq=self._next(),
                    quality=quality,
                    marker_type=marker_type,
                )
            )
        return self._feed(drone_id, pk, now)

    # -- raw MSP ---------------------------------------------------------------------------------
    def add_msp_frame(self, drone_id, frame: bytes, t_recv: float, now=None):
        """Feed one complete raw MSP reply frame ('$M>' ...) exactly as received from the drone."""
        now = t_recv if now is None else now
        cmd, payload = _msp.decode_frame(frame)
        p = self.p
        if cmd == CMD_ALTITUDE and p['use_altitude']:
            alt = _msp.decode_altitude(payload)
            pk = _msp.altitude_packets(
                alt, t_recv, p['baro_lag'], self._next(), p['baro_sigma'], p['vario_sigma'], p['use_vario']
            )
            if p['use_vario']:  # the helper reuses one seq for both packets: dedup is per channel, fine
                pass
            return self._feed(drone_id, pk, now)
        if cmd == CMD_ATTITUDE:
            r, pi, hd = _msp.decode_attitude(payload)
            self._att[drone_id] = (r, pi, hd, t_recv)
            return True
        if cmd == CMD_RAW_IMU and p['use_imu']:
            att = self._att.get(drone_id)
            if att is None or t_recv - att[3] > 0.2:
                return False  # need fresh attitude to rotate the accel
            acc = _msp.decode_raw_imu(payload)
            pk = _msp.accel_packet(
                acc, att[0], att[1], att[2], t_recv, p['imu_lag'], self._next(), p['yaw'], p['mirror'], p['imu_sigma']
            )
            return self._feed(drone_id, [pk], now)
        return False

    # -- output -----------------------------------------------------------------------------------
    def get_state(self, drone_id, now, command_delay_s=0.0) -> FusedState:
        s = self.swarm.drones[drone_id].estimate(now, command_delay_s)
        sd = np.sqrt(np.maximum(np.diag(s.P), 0.0))
        return FusedState(drone_id, now, s.x[:3].copy(), s.x[3:6].copy(), sd[:3], sd[3:6], s.P, s.status, s.health, s)

    # Fused states for all drones.
    def get_all(self, now, command_delay_s=0.0):
        return {d: self.get_state(d, now, command_delay_s) for d in self.swarm.drones}
