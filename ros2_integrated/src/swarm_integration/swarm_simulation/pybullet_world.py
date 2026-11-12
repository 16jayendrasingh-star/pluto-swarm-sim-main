"""Contact-resolving physics using integrated motors, RC link and mismatch models."""
import math
import numpy as np
import pybullet as p
from .rigid_body import G, rotation


class PyBulletWorld:
    def __init__(self, bodies, dt):
        self.bodies = bodies
        self.dt = float(dt)
        self.client = p.connect(p.DIRECT)
        p.setGravity(0, 0, -G, physicsClientId=self.client)
        p.setTimeStep(dt, physicsClientId=self.client)
        floor = p.createCollisionShape(p.GEOM_PLANE, physicsClientId=self.client)
        p.createMultiBody(0, floor, basePosition=[0,0,-0.015], physicsClientId=self.client)
        shape = p.createCollisionShape(p.GEOM_CYLINDER, radius=0.08, height=0.03, physicsClientId=self.client)
        self.uids = {}
        for name, body in bodies.items():
            uid = p.createMultiBody(body.q.mass_kg * body.mismatch.mass_scale, shape,
                                    basePosition=body.p, baseOrientation=p.getQuaternionFromEuler(body.angles),
                                    physicsClientId=self.client)
            p.changeDynamics(uid, -1, localInertiaDiagonal=(np.array(body.q.inertia_kg_m2)*body.mismatch.inertia_scale).tolist(),
                             linearDamping=0, angularDamping=0, lateralFriction=0.5, restitution=0,
                             physicsClientId=self.client)
            p.resetBaseVelocity(uid, linearVelocity=body.v.tolist(),
                                angularVelocity=(rotation(body.angles)@body.rates).tolist(), physicsClientId=self.client)
            self.uids[name] = uid

    def step(self, dt):
        if not math.isclose(dt, self.dt, rel_tol=0.0, abs_tol=1e-12):
            raise ValueError('Motor and physics timesteps must match')
        for name, body in self.bodies.items():
            uid = self.uids[name]
            loads = body.motor_loads(dt)
            q = body.q
            mismatch = body.mismatch
            if mismatch.gust_sd_mps > 0:
                body._gust += -body._gust*dt + mismatch.gust_sd_mps*math.sqrt(2*dt)*body._rng.standard_normal(3)
            wind = np.asarray(mismatch.wind_mps) + body._gust
            force = rotation(body.angles) @ np.array([0.,0.,loads[0]])
            force -= q.linear_drag_n_per_mps * mismatch.drag_scale * (body.v-wind)
            p.applyExternalForce(uid, -1, force.tolist(), body.p.tolist(), p.WORLD_FRAME, physicsClientId=self.client)
            torque = loads[1:] - q.angular_damping_nm_per_radps*body.rates
            p.applyExternalTorque(uid, -1, torque.tolist(), p.LINK_FRAME, physicsClientId=self.client)
        p.stepSimulation(physicsClientId=self.client)
        for name, body in self.bodies.items():
            uid = self.uids[name]
            previous_vz = body.v[2]
            position, quat = p.getBasePositionAndOrientation(uid, physicsClientId=self.client)
            velocity, angular_world = p.getBaseVelocity(uid, physicsClientId=self.client)
            body.p = np.array(position)
            body.v = np.array(velocity)
            body.angles = np.array(p.getEulerFromQuaternion(quat))
            body.rates = rotation(body.angles).T @ angular_world
            body.on_ground = bool(p.getContactPoints(uid, bodyB=0, physicsClientId=self.client))
            if body.p[2] > .02:
                body._airborne = True
            if body.on_ground and body._airborne:
                impact = max(0., -previous_vz)
                body.last_impact_speed = impact
                body.max_impact_speed = max(body.max_impact_speed, impact)
                body.impact_count += 1
                tilt = float(np.max(np.abs(body.angles[:2])))
                body.touchdown_events.append((body.t, impact, tilt))
                body.hard_landing |= impact > 1.0 or tilt > .6
                body._airborne = False

    def close(self):
        if p.isConnected(self.client):
            p.disconnect(self.client)
