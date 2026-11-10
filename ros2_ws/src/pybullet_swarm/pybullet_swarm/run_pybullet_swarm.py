#!/usr/bin/env python
"""
PyBullet-backed adaptation of the supplied four-drone swarm project.
"""
import argparse
import math
import time

import numpy as np
import pybullet as p
import pybullet_data

from pybullet_swarm import swarm_core as core


WORLD = None


class PyBulletWorld:
    def __init__(self, cfg, gui=True):
        self.cfg = cfg
        self.gui = gui
        self.client = p.connect(p.GUI if gui else p.DIRECT)
        if self.client < 0:
            raise RuntimeError("Could not connect to PyBullet")

        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        p.setGravity(0, 0, -9.81)
        self.substeps = 4
        self.physics_dt = cfg.dt / self.substeps
        p.setTimeStep(self.physics_dt)
        p.setRealTimeSimulation(0)
        p.setPhysicsEngineParameter(
            fixedTimeStep=self.physics_dt,
            numSolverIterations=80,
            deterministicOverlappingPairs=1,
        )
        p.loadURDF("plane.urdf")

        if gui:
            p.resetDebugVisualizerCamera(
                cameraDistance=3.8,
                cameraYaw=45,
                cameraPitch=-32,
                cameraTargetPosition=[0, 0, 0.65],
            )
            p.configureDebugVisualizer(p.COV_ENABLE_GUI, 1)

        self.drones = []
        self.num_drones = cfg.num_drones

    def add_drone(self, drone):
        self.drones.append(drone)

    def advance(self):
        for _ in range(self.substeps):
            for d in self.drones:
                d.apply_wrench()
            p.stepSimulation()

    def close(self):
        if p.isConnected(self.client):
            p.disconnect(self.client)


class PyBulletDroneSim:
    MASS = 0.048
    ARM = 0.045
    BODY_Z_OFFSET = 0.025
    MOTOR_MAX_THRUST = 0.30
    ATT_KP = 0.012
    ATT_KD = 0.0014
    YAW_KP = 0.0010
    YAW_KD = 0.00018
    MOTOR_TAU = 0.035

    MOTOR_POSITIONS = (
        ( ARM / math.sqrt(2),  ARM / math.sqrt(2), 0.0),
        (-ARM / math.sqrt(2),  ARM / math.sqrt(2), 0.0),
        (-ARM / math.sqrt(2), -ARM / math.sqrt(2), 0.0),
        ( ARM / math.sqrt(2), -ARM / math.sqrt(2), 0.0),
    )

    def __init__(self, drone_id, init_pos, rng):
        self.id = drone_id
        self.rng = rng
        self.battery_v = 4.15 - 0.03 * (drone_id % 3)
        self.armed = False
        self.motor_thrust = np.zeros(4, dtype=float)
        self.target_thrust = np.zeros(4, dtype=float)
        self.yaw_torque = 0.0
        self._last_rpy = np.zeros(3)

        color_palette = [
            [0.10, 0.42, 0.95, 1.0],
            [0.92, 0.16, 0.16, 1.0],
            [0.85, 0.35, 0.78, 1.0],
            [0.05, 0.75, 0.78, 1.0],
            [0.95, 0.60, 0.10, 1.0],
            [0.35, 0.75, 0.25, 1.0],
        ]
        rgba = color_palette[drone_id % len(color_palette)]
        collision = p.createCollisionShape(
            p.GEOM_BOX, halfExtents=[0.055, 0.055, 0.0125]
        )
        visual = p.createVisualShape(
            p.GEOM_BOX, halfExtents=[0.055, 0.055, 0.0125], rgbaColor=rgba
        )
        start = [
            float(init_pos[0]),
            float(init_pos[1]),
            float(init_pos[2]) + self.BODY_Z_OFFSET,
        ]
        self.body_id = p.createMultiBody(
            baseMass=self.MASS,
            baseCollisionShapeIndex=collision,
            baseVisualShapeIndex=visual,
            basePosition=start,
        )
        p.changeDynamics(
            self.body_id,
            -1,
            lateralFriction=0.7,
            rollingFriction=0.002,
            spinningFriction=0.002,
            linearDamping=0.035,
            angularDamping=0.035,
            restitution=0.02,
            localInertiaDiagonal=[0.00008, 0.00008, 0.00014],
        )
        WORLD.add_drone(self)

    @property
    def pos(self):
        pos, _ = p.getBasePositionAndOrientation(self.body_id)
        return np.array(
            [pos[0], pos[1], max(0.0, pos[2] - self.BODY_Z_OFFSET)],
            dtype=float,
        )

    @property
    def vel(self):
        linear, _ = p.getBaseVelocity(self.body_id)
        return np.asarray(linear, dtype=float)

    @property
    def rpy(self):
        _, quat = p.getBasePositionAndOrientation(self.body_id)
        return np.asarray(p.getEulerFromQuaternion(quat), dtype=float)

    def apply_wrench(self):
        if self.armed:
            p.applyExternalTorque(
                self.body_id, -1, [0.0, 0.0, self.yaw_torque], p.LINK_FRAME
            )
        for thrust, point in zip(self.motor_thrust, self.MOTOR_POSITIONS):
            p.applyExternalForce(
                self.body_id, -1, [0.0, 0.0, float(thrust)],
                list(point), p.LINK_FRAME
            )

    def step(self, rc_roll, rc_pitch, rc_yaw, rc_throttle, rc_aux4, dt, max_z):
        self.armed = rc_aux4 >= 1350
        if self.armed:
            self.battery_v = max(3.30, self.battery_v - 0.0022 * dt)

            max_tilt = math.radians(22.0)
            target_pitch = np.clip((rc_roll - 1500.0) / 200.0, -1, 1) * max_tilt
            target_roll = -np.clip((rc_pitch - 1500.0) / 200.0, -1, 1) * max_tilt

            roll, pitch, yaw = self.rpy
            _, omega = p.getBaseVelocity(self.body_id)
            omega = np.asarray(omega, dtype=float)

            tau_x = self.ATT_KP * (target_roll - roll) - self.ATT_KD * omega[0]
            tau_y = self.ATT_KP * (target_pitch - pitch) - self.ATT_KD * omega[1]
            tau_x = float(np.clip(tau_x, -0.010, 0.010))
            tau_y = float(np.clip(tau_y, -0.010, 0.010))

            throttle_delta = (float(rc_throttle) - 1500.0) / 500.0
            collective = self.MASS * 9.81 * (1.0 + 0.65 * throttle_delta)
            collective = float(np.clip(collective, 0.0, 4.0 * self.MOTOR_MAX_THRUST))

            desired = []
            denom = 4.0 * (self.ARM / math.sqrt(2.0)) ** 2
            for x, y, _ in self.MOTOR_POSITIONS:
                thrust = (
                    collective / 4.0
                    + tau_x * y / denom
                    - tau_y * x / denom
                )
                desired.append(float(np.clip(thrust, 0.0, self.MOTOR_MAX_THRUST)))
            self.target_thrust = np.asarray(desired)

            yaw_torque = -self.YAW_KP * yaw - self.YAW_KD * omega[2]
            self.yaw_torque = float(np.clip(yaw_torque, -0.001, 0.001))
        else:
            self.target_thrust[:] = 0.0
            self.yaw_torque = 0.0

        alpha = min(1.0, dt / max(1e-4, self.MOTOR_TAU))
        self.motor_thrust += alpha * (self.target_thrust - self.motor_thrust)

        if self.id == WORLD.num_drones - 1:
            WORLD.advance()


def run():
    global WORLD
    parser = argparse.ArgumentParser(
        description="Run the supplied four-drone swarm planner in PyBullet."
    )
    parser.add_argument("--task", choices=["line", "circle", "both"], default="both")
    parser.add_argument("--drones", type=int, default=4)
    parser.add_argument("--orbit-speed", type=float, default=0.65)
    parser.add_argument("--no-gui", action="store_true",
                        help="Run headless (no PyBullet or Matplotlib windows).")
    parser.add_argument("--open-loop", action="store_true")
    parser.add_argument("--test-occlusion", action="store_true")
    args = parser.parse_args()

    if args.drones != 4:
        print("Note: this project is configured and visually tuned for four drones.")

    cfg = core.SwarmConfig(
        num_drones=args.drones,
        task_mode=args.task,
        circle_orbit_omega=args.orbit_speed,
        enable_drift_correction=not args.open_loop,
        simulate_occlusion=args.test_occlusion,
    )

    WORLD = PyBulletWorld(cfg, gui=not args.no_gui)
    core.PlutoDroneSim = PyBulletDroneSim

    print("PyBullet swarm simulation starting.")
    print("Physics: rigid-body quadrotors, gravity, collision shapes, motor thrust and attitude torques.")
    print("Note: this is a simplified research simulation model, not a calibrated Pluto Nano digital twin.")

    try:
        core.run_simulation(cfg, show_live_plot=not args.no_gui)
        if not args.no_gui:
            print("Mission complete. Close the PyBullet window to exit.")
            while p.isConnected(WORLD.client):
                time.sleep(0.2)
    finally:
        if WORLD is not None:
            WORLD.close()


if __name__ == "__main__":
    run()
