"""Non-ROS synthetic acceleration plant for controller checks. Not a Pluto flight simulator."""

from __future__ import annotations
import argparse, math, time
from collections import deque, Counter
import numpy as np
from swarm_v4.controller.core import Config, SwarmController, State, Reference, Heading


def smooth_envelope(t):
    if t <= 0:
        return 0.0, 0.0, 0.0
    if t >= 3:
        return 1.0, 0.0, 0.0
    u = t / 3
    f = 10 * u**3 - 15 * u**4 + 6 * u**5
    df = (30 * u * u - 60 * u**3 + 30 * u**4) / 3
    ddf = (60 * u - 180 * u * u + 120 * u**3) / 9
    return f, df, ddf


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--drones', type=int, default=4)
    p.add_argument('--seconds', type=float, default=12.0)
    p.add_argument('--task', choices=['line', 'circle'], default='circle')
    args = p.parse_args()
    n = args.drones
    if not 4 <= n <= 10:
        raise ValueError('Need 4-10 drones')
    cfg = Config()
    ctl = SwarmController(cfg)
    start = []
    for i in range(n):
        if args.task == 'circle':
            R = 1.25
            theta = 2 * math.pi * i / n
            start.append(np.array([R * math.cos(theta), R * math.sin(theta), 0.90]))
        else:
            sep = min(0.70, 5.04 / (n - 1))
            start.append(np.array([(i - (n - 1) / 2) * sep, 0.0, 0.90]))
    state = np.stack(start)
    velocity = np.zeros_like(state)
    actual_acc = np.zeros_like(state)
    # Synthetic 80ms measurement delay replayed + constant velocity extrapolation.
    hist = deque(maxlen=30)
    err = []
    distance = []
    statuses = Counter()
    dur = []
    dt = 0.02
    for k in range(round(args.seconds / dt)):
        now = 10.0 + k * dt
        t = k * dt
        env, de, dd = smooth_envelope(t - 1.0)
        desired = []
        states = {}
        refs = {}
        yaws = {}
        for i in range(n):
            drone = f'D{i+1}'
            argphase = 2 * math.pi * (t - 1.0) / 6 - 2 * math.pi * i / n
            omega = 2 * math.pi / 6
            z = 0.90 + env * 0.08 * math.sin(argphase)
            vz = 0.08 * (de * math.sin(argphase) + env * omega * math.cos(argphase))
            az = 0.08 * (
                dd * math.sin(argphase) + 2 * de * omega * math.cos(argphase) - env * omega**2 * math.sin(argphase)
            )
            target = start[i] + np.array([0.0, 0.0, z - 0.90])
            desired.append(target)
            refs[drone] = Reference(drone, target, np.array([0.0, 0.0, vz]), np.array([0.0, 0.0, az]), now + 0.03, now)
            sample_t, oldp, oldv = hist[0] if hist else (now, state.copy(), velocity.copy())
            # Hist contains at most 80 ms old sample based on explicit timestamps.
            for t_h, p_h, v_h in reversed(hist):
                if t_h <= now - 0.08:
                    sample_t, oldp, oldv = t_h, p_h, v_h
                    break
            # Model what the GCS Kalman has already done: extrapolate to actuator time.
            predp = oldp[i] + (now + 0.03 - sample_t) * oldv[i]
            states[drone] = State(drone, predp, oldv[i], now + 0.03, now, 0.006, True, 'TRACKING', 0.018)
            yaws[drone] = Heading(0.0, now, now)
        t0 = time.perf_counter()
        result = ctl.step(now, states, refs, yaws, 'WAVE')
        dur.append((time.perf_counter() - t0) * 1e3)
        statuses[result.status] += 1
        if result.status != 'SAFE_CANDIDATE':
            print('CONTROL BLOCKED at t=', round(t, 2), result.reason)
            break
        accel = np.stack([result.commands[f'D{i+1}'].accel for i in range(n)])
        # First-order acceleration response; NOT modeled aerodynamic propeller dynamics.
        actual_acc += dt / 0.075 * (accel - actual_acc)
        velocity += actual_acc * dt
        state += velocity * dt
        hist.append((now, state.copy(), velocity.copy()))
        err.extend(list(np.linalg.norm(state - np.stack(desired), axis=1)))
        distance.append(min(np.linalg.norm(state[i] - state[j]) for i in range(n) for j in range(i + 1, n)))
    a = np.array(err)
    print(
        {
            'drones': n,
            'task': args.task,
            'completed_ticks': sum(statuses.values()),
            'statuses': dict(statuses),
            'rms_position_m': round(float(np.sqrt(np.mean(a * a))), 4) if len(a) else None,
            'max_position_error_m': round(float(a.max()), 4) if len(a) else None,
            'min_separation_m': round(float(min(distance)), 4) if distance else None,
            'compute_p95_ms': round(float(np.percentile(dur, 95)), 3) if dur else None,
            'plant': 'illustrative double-integrator with 75ms accel lag; NOT Pluto validated',
        }
    )


if __name__ == '__main__':
    main()
