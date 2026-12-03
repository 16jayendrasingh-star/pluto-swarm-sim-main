"""Central, deadlock-free bounded local phase recovery.

All drones retain the *same nominal mission clock*. This module chooses small
per-drone virtual-time corrections; it does not control motors or replace PID.
A centralized strictly convex quadratic objective and linear constraints mean
no drone requests conflicting accelerations from its neighbors.

The exp(3.5*normalized_error**2) term is a bounded *gain schedule*, not a
physical error law nor the previous global exp(-3.5*max_error**2) gate.

WHAT THIS FILE DOES:
  Keeps the swarm's wave choreography in step. If one drone lags behind its nominal trajectory,
  this module nudges that drone's *virtual clock* slightly faster (and others slower) instead of
  pausing the whole swarm.

HOW IT WORKS:
  1. estimate_lag(): projects each drone's tracking error onto the direction of its nominal
     trajectory to get a signed "time lag" in seconds (ignoring sensor-noise-sized errors).
  2. update(): removes the swarm-average lag (the PID loops own common error), turns the remaining
     relative lag into a bounded speed correction via a gain schedule, then solves ONE centralised
     convex QP (SLSQP) for all drones at once. Constraints: corrections sum to zero (average clock
     preserved), speed/slew/offset limits, and - for circles - neighbouring drones keep a minimum
     angular gap. One global solve means no two drones ever ask for conflicting corrections.
  3. If no valid allocation exists, CoordinationInfeasible is raised and the planner stops the wave.
"""

from __future__ import annotations
from dataclasses import dataclass
import math
import numpy as np
from scipy.optimize import Bounds, LinearConstraint, minimize
from ..swarm_size import check_drone_count


class CoordinationInfeasible(RuntimeError):
    """The constrained phase-correction allocation has no valid solution."""


@dataclass
class PhaseSyncConfig:
    exp_gain: float = 3.5
    lag_reference_s: float = 0.25
    exp_output_gain: float = 0.115
    max_speed_delta: float = 0.24
    speed_slew_per_s: float = 0.55
    max_offset_s: float = 0.15
    restore_per_s: float = 0.70
    lag_filter_tau_s: float = 0.16
    lag_deadband_s: float = 0.035
    uncertainty_gate: float = 0.65
    max_lag_estimate_s: float = 0.45
    accel_observation_horizon_s: float = 0.30
    min_observability: float = 1e-5
    smooth_neighbor_weight: float = 0.08
    smooth_speed_weight: float = 0.12
    restore_offset_weight: float = 0.15


@dataclass
class PhaseSyncResult:
    rates: dict[str, float]
    offset_seconds: dict[str, float]
    accelerations: dict[str, float]
    raw_lag_seconds: dict[str, float]
    relative_lag_seconds: dict[str, float]
    saturated: bool
    solver: str


class LocalPhaseCoordinator:
    """One global optimizer for N relative time corrections, never peer commands."""

    def __init__(self, ids: list[str], cfg: PhaseSyncConfig | None = None):
        check_drone_count(len(ids), 'Phase coordinator')
        if len(ids) != len(set(ids)):
            raise ValueError('Phase coordinator needs distinct drone IDs')
        self.ids = list(ids)
        self.cfg = cfg or PhaseSyncConfig()
        n = len(ids)
        self.offset = np.zeros(n, dtype=float)  # seconds of trajectory lead
        self.delta_rate = np.zeros(n, dtype=float)  # dimensionless (rate - 1)
        self.lag = np.zeros(n, dtype=float)
        self.lag_ready = False

    # Along-trajectory time lag (s) of one drone vs its nominal reference, with a noise dead-band.
    def estimate_lag(self, reference, state, execution_time: float, sigma_m: float) -> float:
        """Estimate along-trajectory time lag, not 3-D absolute tracking error.

        Position+velocity weighted least-squares projection onto the tangent
        of the nominal trajectory. Near a wave turning point velocity tends
        to zero but acceleration makes timing observable through velocity.
        This returns zero if movement is locally unobservable.
        """
        q = self.cfg
        dt = float(np.clip(execution_time - state.stamp, 0.0, 0.25))
        predicted_pos = state.position + state.velocity * dt
        e_p = reference.position - predicted_pos
        e_v = reference.velocity - state.velocity
        v = reference.velocity
        a = reference.acceleration
        T = q.accel_observation_horizon_s
        energy = float(v @ v + (T * T) * (a @ a))
        if energy < q.min_observability:
            return 0.0
        numer = float(v @ e_p + (T * T) * (a @ e_v))
        lag = numer / (energy + q.min_observability)
        # Ignore sub-noise timing errors, not every small PID position error.
        noise_deadband = max(q.lag_deadband_s, q.uncertainty_gate * sigma_m / math.sqrt(energy))
        lag = np.sign(lag) * max(0.0, abs(lag) - noise_deadband)
        return float(np.clip(lag, -q.max_lag_estimate_s, q.max_lag_estimate_s))

    # Solve the central QP that allocates per-drone speed-ups/slow-downs; returns rates and time offsets.
    def update(
        self,
        observed_lags: dict[str, float],
        dt: float,
        *,
        circle_radius: float | None = None,
        rotation_omega: float = 0.0,
        horizontal_clearance: float = 0.5,
        circle_order: list[str] | None = None,
    ) -> PhaseSyncResult:
        """Allocate bounded speed-ups / slowdowns while preserving average clock.

        For a circle, adjacent angular order and horizontal chord clearance
        are enforced at the next virtual-time step. The output also requires
        runtime/trajectory safety validation by the independent supervisor.
        """
        if set(observed_lags) != set(self.ids):
            raise ValueError('Need exactly one lag observation per drone')
        if not 0 < dt <= 0.15:
            raise ValueError('dt must be in (0, 0.15] seconds')
        if circle_order is not None and (len(circle_order) != len(self.ids) or set(circle_order) != set(self.ids)):
            raise ValueError('circle_order must contain every drone exactly once')
        q = self.cfg
        n = len(self.ids)
        # Optimization vectors are ID indexed; circular *neighbors* are
        # identified from the Hungarian slot assignment, never the ID order.
        ring = [self.ids.index(d) for d in (circle_order or self.ids)]
        measured = np.array([observed_lags[k] for k in self.ids], dtype=float)
        if not np.isfinite(measured).all():
            raise ValueError('Non-finite phase lag')
        alpha = 1 - math.exp(-dt / q.lag_filter_tau_s)
        if not self.lag_ready:
            self.lag = measured.copy()
            self.lag_ready = True
        else:
            self.lag = (1 - alpha) * self.lag + alpha * measured
        # Remove collective lag. The cascaded PIDs are responsible for common
        # tracking error; compensating it via a global clock is undesirable.
        relative = self.lag - float(np.mean(self.lag))
        normalized = np.minimum(np.abs(relative) / q.lag_reference_s, 1.0)
        # Signed, normalized exponential gain: exp(+3.5 e^2) - 1.
        correction = np.sign(relative) * np.minimum(
            q.max_speed_delta, q.exp_output_gain * np.expm1(q.exp_gain * normalized**2)
        )
        correction -= np.mean(correction)
        # Gradually erase local offsets once the swarm re-synchronizes.
        preferred = correction - q.restore_per_s * self.offset
        preferred -= np.mean(preferred)

        # Bounds include speed/jerk, offset, and *braking distance* before
        # hitting the offset budget (prevents a speed command that cannot
        # decelerate in time).
        maxstep = q.speed_slew_per_s * dt
        lower = np.maximum(-q.max_speed_delta, self.delta_rate - maxstep)
        upper = np.minimum(q.max_speed_delta, self.delta_rate + maxstep)
        lower = np.maximum(lower, (-q.max_offset_s - self.offset) / dt)
        upper = np.minimum(upper, (q.max_offset_s - self.offset) / dt)
        remaining_plus = np.maximum(0.0, q.max_offset_s - self.offset)
        remaining_minus = np.maximum(0.0, q.max_offset_s + self.offset)
        stop = q.speed_slew_per_s * dt
        # Reserve next-step travel before the rate can decelerate.
        upper = np.minimum(upper, -stop + np.sqrt(stop * stop + 2 * q.speed_slew_per_s * remaining_plus))
        lower = np.maximum(lower, stop - np.sqrt(stop * stop + 2 * q.speed_slew_per_s * remaining_minus))
        if np.any(lower > upper + 1e-8):
            raise CoordinationInfeasible('Offset/slew bounds cannot be satisfied')
        linear = [LinearConstraint(np.ones((1, n)), 0.0, 0.0)]
        if circle_radius is not None:
            if circle_radius <= 0 or rotation_omega <= 0:
                raise CoordinationInfeasible('Invalid circle geometry/speed')
            if n > 1:
                if circle_radius <= horizontal_clearance / 2:
                    raise CoordinationInfeasible('Invalid circle geometry/speed')
                base_gap = 2 * math.pi / n
                min_gap = 2 * math.asin(horizontal_clearance / (2 * circle_radius))
                # Enforce cyclic order for all pairs of consecutive slots.
                # Explicit wrap includes the final-to-first angular gap.
                rows = []
                limits = []
                for k in range(n):
                    i = ring[k]
                    j = ring[(k + 1) % n]
                    row = np.zeros(n)
                    row[j] += rotation_omega * dt
                    row[i] -= rotation_omega * dt
                    rows.append(row)
                    current_gap = base_gap + rotation_omega * (self.offset[j] - self.offset[i])
                    room = max(0.0, (current_gap - min_gap) / rotation_omega)
                    # A purely next-step collision constraint can select a rate
                    # that cannot be braked before the FOLLOWING update. Reserve
                    # stopping room for the closing adjacent pair. The relative
                    # braking bound is deliberately one drone's slew authority,
                    # not the (often unavailable) sum of both drones' authority.
                    a = q.speed_slew_per_s
                    minimum_relative_rate = a * dt - math.sqrt((a * dt) ** 2 + 2 * a * room)
                    limits.append(max(min_gap - current_gap, rotation_omega * dt * minimum_relative_rate))
                linear.append(LinearConstraint(np.asarray(rows), np.asarray(limits), np.inf))

        neighbor = np.zeros((n, n))
        for k in range(n):
            i = ring[k]
            j = ring[(k + 1) % n]
            neighbor[k, i] = 1.0
            neighbor[k, j] = -1.0

        def objective(d):
            e = d - preferred
            s = d - self.delta_rate
            o = self.offset + dt * d
            smooth = neighbor @ d
            return 0.5 * (
                e @ e
                + q.smooth_speed_weight * (s @ s)
                + q.restore_offset_weight * (o @ o)
                + q.smooth_neighbor_weight * (smooth @ smooth)
            )

        def gradient(d):
            return (
                (d - preferred)
                + q.smooth_speed_weight * (d - self.delta_rate)
                + q.restore_offset_weight * dt * (self.offset + dt * d)
                + q.smooth_neighbor_weight * (neighbor.T @ (neighbor @ d))
            )

        # Warm start from a feasible neutral rate if possible, then prior rate.
        guess = np.clip(self.delta_rate, lower, upper)
        if np.all(lower <= 0) and np.all(upper >= 0):
            guess = np.zeros(n)
        result = minimize(
            objective,
            guess,
            jac=gradient,
            method='SLSQP',
            bounds=Bounds(lower, upper),
            constraints=linear,
            options={'maxiter': 60, 'ftol': 1e-10, 'disp': False},
        )
        d = np.asarray(result.x, dtype=float)
        if not result.success or abs(float(d.sum())) > 1e-5 or np.any(d < lower - 1e-6) or np.any(d > upper + 1e-6):
            raise CoordinationInfeasible('Central phase QP failed: ' + str(result.message))
        if circle_radius is not None and n > 1:
            future = self.offset + dt * d
            ordered = future[ring]
            gaps = 2 * math.pi / n + rotation_omega * (np.roll(ordered, -1) - ordered)
            min_gap = 2 * math.asin(horizontal_clearance / (2 * circle_radius))
            if np.min(gaps) < min_gap - 1e-6:
                raise CoordinationInfeasible('Predicted circle angular spacing below safe gap')
        previous = self.delta_rate.copy()
        self.delta_rate = d
        self.offset = np.clip(self.offset + dt * d, -q.max_offset_s, q.max_offset_s)
        derivative = (d - previous) / dt
        return PhaseSyncResult(
            rates={k: float(1 + d[i]) for i, k in enumerate(self.ids)},
            offset_seconds={k: float(self.offset[i]) for i, k in enumerate(self.ids)},
            accelerations={k: float(derivative[i]) for i, k in enumerate(self.ids)},
            raw_lag_seconds={k: float(self.lag[i]) for i, k in enumerate(self.ids)},
            relative_lag_seconds={k: float(relative[i]) for i, k in enumerate(self.ids)},
            saturated=bool(
                np.any(np.isclose(np.abs(d), q.max_speed_delta, atol=0.01))
                or np.any(np.isclose(np.abs(self.offset), q.max_offset_s, atol=0.012))
            ),
            solver='centralized_constrained_slsqp',
        )
