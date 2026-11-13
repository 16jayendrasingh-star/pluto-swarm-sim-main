"""Independent graded fault supervisor for multi-drone swarm flight safety.

WHAT THIS FILE DOES:
  Monitors swarm health, tracking quality, inter-drone distances, geofences, and attitude telemetry
  independently of the mission planner. It commands graded failsafe actions (COAST, HOLD, LAND, DISARM)
  to ensure safety without abrupt catastrophic disarms.

HOW IT WORKS:
  1. Input Evaluation:
     - Ingests fused state estimates, optical detection ages, controller diagnostics, and plant telemetry.
  2. Safety Thresholds:
     - Pairwise Separation: Estimated inter-drone center distances must exceed `hard_sep_m` (default 0.36 m).
     - Geofence Boundary: Drones must remain within operational bounds (`area` and `z_range`).
     - Sensor Staleness: Gaps exceeding `hold_gap_s` trigger HOLD; gaps exceeding `lost_gap_s` trigger LAND.
     - Attitude & Flight Envelope: Extreme tilt (> 40 deg triggers LAND, > 60 deg triggers single-drone DISARM).
  3. Graded Escalation:
     - CONTINUE: Nominal trajectory execution.
     - HOLD: Drones freeze position in place with relaxed estimation gates.
     - LAND: Drones descend at controlled sink rate down to ground touchdown and motor disarming.
     - DISARM: Motor cut allowed only post-touchdown or for an individual flyaway/tumbling drone.
"""

from __future__ import annotations
from dataclasses import dataclass, field
import math
import numpy as np
from swarm_v4.swarm_size import min_flying_drones


@dataclass
class SupervisorConfig:
    hard_sep_m: float = 0.36  # estimated centre separation below which HOLD is forced
    breach_land_after_s: float = 0.8  # separation still < hard_sep this long after HOLD -> LAND all
    coast_s: float = 0.30  # detection gap tolerated while the estimator coasts
    hold_gap_s: float = 0.70  # gap beyond which swarm HOLDs
    lost_gap_s: float = 1.20  # gap beyond which the drone is treated as blind -> LAND (that drone)
    max_sigma_m: float = 0.12  # sigma above which the drone is treated as degraded
    area: tuple = (-2.78, 2.78, -2.78, 2.78)  # nominal operating area (x0,x1,y0,y1)
    z_range: tuple = (-0.10, 2.20)
    geofence_land_tol_m: float = 0.10  # outside area by more than this -> that drone LANDs
    geofence_kill_tol_m: float = 0.80  # outside area by more than this -> that drone DISARMed (flyaway)
    kill_tilt_rad: float = math.radians(60.0)
    land_tilt_rad: float = math.radians(40.0)
    emergency_hold_s: float = 0.0  # controller tier-2 emergency -> HOLD immediately
    emergency_land_after_s: float = 2.0  # emergency persisting this long -> LAND all
    hold_timeout_s: float = 6.0  # HOLD that cannot clear within this long -> LAND all
    clear_dwell_s: float = 1.0  # all fault conditions clear for this long -> HOLD may be released
    # LAND descent: a reference height integrated at a sink rate that decays with height above the ground,
    #   v(h) = touchdown + (sink - touchdown) * (1 - exp(-h / slowdown_height))
    # fast high up, smoothly slowing to the touchdown speed at the ground (no bounce). See FaultSupervisor._land_ref.
    land_sink_mps: float = 0.25  # descent rate high above the ground
    land_touchdown_sink_mps: float = 0.08  # descent rate at contact
    land_slowdown_height_m: float = 0.25  # decay length: at this height the rate has dropped 63% of the way
    land_start_ramp_s: float = 0.8  # the sink rate fades in over this time (no velocity step when LAND starts)
    land_max_lead_m: float = 0.12  # the reference never runs further than this below the drone (no dive if it lags)
    # The reference stops below the ground so the drone is held down after contact. -0.04 let a light drone with excess
    # thrust float ~2 cm back up and drop when disarmed (0.68 m/s); -0.08 kept every drone on the ground.
    land_floor_z_m: float = -0.08
    blind_sink_mps: float = 0.18  # open-loop sink for drones with no valid camera state
    touchdown_z_m: float = 0.06
    touchdown_speed_mps: float = 0.05  # must be below land_touchdown_sink_mps: never disarm while still descending
    touchdown_dwell_s: float = 0.40
    link_loss_hold_s: float = 0.50  # no RC uplink acknowledgement this long -> flag (cannot act)


@dataclass
class FaultRecord:
    t: float
    drone: str | None
    kind: str
    severity: str  # INFO / WARN / HOLD / LAND / DISARM
    detail: str = ''


@dataclass
class SupervisorInput:
    t: float
    phase: str
    estimates: dict  # id -> FusedState (position, velocity, pos_sigma, status)
    last_detection_t: dict  # id -> time of last accepted camera detection (or None)
    controller_diag: dict | None = None  # SwarmController.step diagnostics (needs 'emergency','tier')
    attitude: dict | None = None  # id -> (roll_rad, pitch_rad) telemetry, optional
    link_ok: dict | None = None  # id -> bool, optional
    armed: dict | None = None  # id -> bool


@dataclass
class SupervisorDecision:
    swarm_mode: str
    drone_mode: dict
    overrides: dict  # id -> (pos[3], vel[3], acc[3]) for HOLD/LAND drones
    disarm: set
    controller_phase: str  # 'HOLD' | 'LAND' | phase passthrough
    new_faults: list
    resume_ok: bool = False


class FaultSupervisor:
    def __init__(self, ids, cfg: SupervisorConfig | None = None):
        self.cfg = cfg or SupervisorConfig()
        self.ids = list(ids)
        self.mode = {d: 'NOMINAL' for d in self.ids}
        self.swarm_mode = 'CONTINUE'
        self.hold_ref = {}
        self.land_xy = {}
        self.land_z_ref = {}
        self._land_t0 = {}
        self._land_last = {}
        self.faults = []
        self._latched = set()
        self._emerg_since = None
        self._breach_since = None
        self._hold_since = None
        self._clear_since = None
        self._touch_since = {}
        self.disarmed = set()
        self.landed = set()
        self.stats = {'hold_events': 0, 'land_events': 0, 'disarm_events': 0}

    # ------------------------------------------------------------------ helpers
    # Records an event record to the latched fault history list.
    def _log(self, t, drone, kind, sev, detail=''):
        key = (drone, kind)
        rec = FaultRecord(t, drone, kind, sev, detail)
        if key not in self._latched:
            self._latched.add(key)
            self.faults.append(rec)
            return rec
        return None

    # Returns list of active drone IDs that have not been disarmed.
    def _flying(self):
        return [d for d in self.ids if self.mode[d] not in ('DISARMED',)]

    # Freezes the current estimated 3D position of drone d as a stationary hold setpoint.
    def _freeze(self, d, est):
        self.hold_ref[d] = est.position.copy()

    # Transitions drone d into HOLD mode and freezes its reference position.
    def _to_hold(self, t, d, est):
        if self.mode[d] == 'NOMINAL':
            self.mode[d] = 'HOLD'
            self._freeze(d, est)

    # Transitions drone d into LAND mode with vertical descent trajectory.
    def _to_land(self, t, d, est):
        if self.mode[d] in ('NOMINAL', 'HOLD'):
            self.mode[d] = 'LAND'
            self.land_xy[d] = est.position[:2].copy()
            self.land_z_ref[d] = float(est.position[2])
            self._land_t0[d] = t
            self._land_last[d] = (t, 0.0)  # (time, sink rate) of the previous reference update
            self.stats['land_events'] += 1

    # Smooth LAND reference: integrate the height at a sink rate that decays exponentially near the ground.
    def _land_ref(self, t, d, z_est):
        """(z_ref, vz_ref, az_ref) for a landing drone.

        v(h) = v_td + (v_sink - v_td) * (1 - exp(-h / h0)), h = reference height above ground: fast high up, smoothly
        slowing to v_td at contact. The rate fades in over land_start_ramp_s (smoothstep) so LAND never starts with a
        velocity step, and the reference is kept within land_max_lead_m of the drone so a lagging drone is never
        dragged into a dive (the old reference sat 0.35 m below the drone, so the PID always descended at max speed).
        """
        c = self.cfg
        t_prev, v_prev = self._land_last.get(d, (t, 0.0))
        dt = min(max(t - t_prev, 0.0), 0.1)
        zr = self.land_z_ref[d]
        h = max(zr, 0.0)
        u = min(max((t - self._land_t0.get(d, t)) / max(c.land_start_ramp_s, 1e-6), 0.0), 1.0)
        fade = u * u * (3 - 2 * u)
        v = fade * (c.land_touchdown_sink_mps + (c.land_sink_mps - c.land_touchdown_sink_mps)
                    * (1.0 - math.exp(-h / c.land_slowdown_height_m)))
        # taper into the floor over its last 3 cm (no velocity step when the reference stops)
        v = min(v, max(zr - c.land_floor_z_m, 0.0) * c.land_touchdown_sink_mps / 0.03)
        zr = max(zr - v * dt, c.land_floor_z_m)
        zr = max(zr, z_est - c.land_max_lead_m)  # never far below a lagging drone
        self.land_z_ref[d] = zr
        self._land_last[d] = (t, v)
        a = -(v - v_prev) / dt if dt > 0 else 0.0  # d(-v)/dt: positive while the descent slows down
        return zr, -v, float(np.clip(a, -1.0, 1.0))

    # ------------------------------------------------------------------ main
    # Evaluates swarm safety rules (separation, geofence, tilt, sensor loss) and returns supervisory decisions.
    def update(self, inp: SupervisorInput) -> SupervisorDecision:
        c = self.cfg
        t = inp.t
        new = []
        est = inp.estimates

        def note(r):
            if r:
                new.append(r)

        flying = [d for d in self.ids if self.mode[d] != 'DISARMED' and (inp.armed is None or inp.armed.get(d, True))]
        hold_trigger = []
        land_trigger = []
        kill_trigger = []
        # ---- perception: gap & sigma -----------------------------------------------------------
        for d in flying:
            e = est[d]
            last = inp.last_detection_t.get(d)
            gap = math.inf if last is None else t - last
            blind = (e.status == 'LOST') or gap > c.lost_gap_s
            if blind:
                land_trigger.append(d)
                note(self._log(t, d, 'PERCEPTION_LOST', 'LAND', f'gap={gap:.2f}s status={e.status}'))
            elif gap > c.hold_gap_s or e.status == 'DEGRADED':
                hold_trigger.append(d)
                note(self._log(t, d, 'PERCEPTION_GAP', 'HOLD', f'gap={gap:.2f}s status={e.status}'))
            elif gap > c.coast_s:
                note(self._log(t, d, 'PERCEPTION_COAST', 'WARN', f'gap={gap:.2f}s'))
            elif max(e.pos_sigma) > c.max_sigma_m:
                hold_trigger.append(d)
                note(self._log(t, d, 'SIGMA_HIGH', 'HOLD', f'sigma={max(e.pos_sigma):.3f}'))
        # ---- geofence (estimated) ---------------------------------------------------------------
        x0, x1, y0, y1 = c.area
        zlo, zhi = c.z_range
        for d in flying:
            if d in land_trigger:
                continue
            x, y, z = est[d].position
            out = max(x0 - x, x - x1, y0 - y, y - y1, 0.0)
            if out > c.geofence_kill_tol_m or z > zhi + 0.5:
                kill_trigger.append(d)
                note(self._log(t, d, 'FLYAWAY', 'DISARM', f'outside by {out:.2f} m z={z:.2f}'))
            elif out > c.geofence_land_tol_m or z > zhi or (z < zlo and self.mode[d] != 'LAND'):
                land_trigger.append(d)
                note(self._log(t, d, 'GEOFENCE', 'LAND', f'outside by {out:.2f} m z={z:.2f}'))
        # ---- attitude telemetry -----------------------------------------------------------------
        if inp.attitude:
            for d in flying:
                a = inp.attitude.get(d)
                if a is None:
                    continue
                tilt = max(abs(a[0]), abs(a[1]))
                if tilt > c.kill_tilt_rad:
                    kill_trigger.append(d)
                    note(self._log(t, d, 'EXTREME_TILT', 'DISARM', f'tilt={math.degrees(tilt):.0f} deg'))
                elif tilt > c.land_tilt_rad:
                    land_trigger.append(d)
                    note(self._log(t, d, 'HIGH_TILT', 'LAND', f'tilt={math.degrees(tilt):.0f} deg'))
        # ---- link -------------------------------------------------------------------------------
        if inp.link_ok:
            for d in flying:
                if inp.link_ok.get(d) is False:
                    note(
                        self._log(
                            t,
                            d,
                            'RC_LINK_LOSS',
                            'WARN',
                            'cannot command this drone; airframe failsafe unknown (UNVERIFIED)',
                        )
                    )
        # ---- separation (from estimates only) --------------------------------------------------
        breach = False
        fl = [d for d in flying if d not in land_trigger and d not in kill_trigger]
        for i, a in enumerate(fl):
            for b in fl[i + 1 :]:
                dist = float(np.linalg.norm(est[a].position - est[b].position))
                if dist < c.hard_sep_m:
                    breach = True
                    hold_trigger.extend([a, b])
                    note(self._log(t, a, 'SEPARATION_BREACH', 'HOLD', f'{a}/{b} {dist:.3f}<{c.hard_sep_m}'))
        if breach:
            self._breach_since = self._breach_since if self._breach_since is not None else t
        else:
            self._breach_since = None
        # ---- controller emergency ----------------------------------------------------------------
        emerg = bool(inp.controller_diag and inp.controller_diag.get('emergency'))
        if emerg:
            self._emerg_since = self._emerg_since if self._emerg_since is not None else t
            note(self._log(t, None, 'CONTROLLER_EMERGENCY', 'HOLD', 'tier-2 best-effort separation command'))
            hold_trigger.extend(flying)
        else:
            self._emerg_since = None
        # ---- apply drone-level escalation ----------------------------------------------------------
        for d in set(kill_trigger):
            if d not in self.disarmed:
                self.disarmed.add(d)
                self.mode[d] = 'DISARMED'
                self.stats['disarm_events'] += 1
        for d in set(land_trigger):
            self._to_land(t, d, est[d])
        any_trigger = bool(hold_trigger or land_trigger or kill_trigger)
        if any_trigger and self.swarm_mode == 'CONTINUE':
            self.swarm_mode = 'HOLD'
            self._hold_since = t
            self._clear_since = None
            self.stats['hold_events'] += 1
        if self.swarm_mode == 'HOLD':
            for d in [x for x in self.ids if self.mode[x] == 'NOMINAL']:
                self._to_hold(t, d, est[d])
            if any_trigger:
                self._clear_since = None
            else:
                self._clear_since = self._clear_since if self._clear_since is not None else t
        # ---- escalation to swarm LAND -------------------------------------------------------------
        esc = None
        if self._breach_since is not None and t - self._breach_since > c.breach_land_after_s:
            esc = 'separation breach persists'
        if self._emerg_since is not None and t - self._emerg_since > c.emergency_land_after_s:
            esc = 'controller emergency persists'
        if self.swarm_mode == 'HOLD' and self._hold_since is not None and t - self._hold_since > c.hold_timeout_s:
            esc = 'hold timeout'
        need = min_flying_drones(len(self.ids))  # 4 for n>=4; for a smaller swarm every drone is needed
        if (
            sum(1 for d in self.ids if self.mode[d] in ('LAND', 'DISARMED')) > len(self.ids) - need
            and self.swarm_mode != 'LAND'
        ):
            esc = f'fewer than {need} drones remain flying'
        if esc and self.swarm_mode != 'LAND':
            self.swarm_mode = 'LAND'
            note(self._log(t, None, 'SWARM_LAND', 'LAND', esc))
            for d in [x for x in self.ids if self.mode[x] in ('NOMINAL', 'HOLD')]:
                self._to_land(t, d, est[d])
        # ---- landing / touchdown ---------------------------------------------------------------------
        for d in self.ids:
            if self.mode[d] != 'LAND':
                continue
            e = est[d]
            z = float(e.position[2])
            vz = abs(float(e.velocity[2]))
            if z < c.touchdown_z_m and np.linalg.norm(e.velocity) < c.touchdown_speed_mps:
                self._touch_since.setdefault(d, t)
                if t - self._touch_since[d] >= c.touchdown_dwell_s:
                    self.mode[d] = 'DISARMED'
                    self.disarmed.add(d)
                    self.landed.add(d)
                    self.stats['disarm_events'] += 1
                    note(self._log(t, d, 'TOUCHDOWN_DISARM', 'INFO', f'z={z:.3f}'))
            else:
                self._touch_since.pop(d, None)
        # ---- overrides ---------------------------------------------------------------------------------
        over = {}
        dt_land = 0.0
        for d in self.ids:
            m = self.mode[d]
            e = est[d]
            if m == 'HOLD':
                p = self.hold_ref[d]
                over[d] = (p.copy(), np.zeros(3), np.zeros(3))
            elif m == 'LAND':
                z = float(e.position[2])
                blind = (
                    (e.status == 'LOST')
                    or (inp.last_detection_t.get(d) is None)
                    or (t - inp.last_detection_t[d] > c.lost_gap_s)
                )
                if blind:
                    # no valid camera state: open-loop sink from the coasting estimate (unchanged behaviour)
                    xy = e.position[:2]
                    over[d] = (np.array([xy[0], xy[1], z - 0.5]), np.array([0.0, 0.0, -c.blind_sink_mps]), np.zeros(3))
                    self.land_z_ref[d] = z  # if vision returns, the smooth descent resumes from here
                    self._land_last[d] = (t, c.blind_sink_mps)
                else:
                    xy = self.land_xy[d]
                    zr, vz, az = self._land_ref(t, d, z)
                    over[d] = (np.array([xy[0], xy[1], zr]), np.array([0.0, 0.0, vz]), np.array([0.0, 0.0, az]))
        mode_phase = (
            'LAND'
            if self.swarm_mode == 'LAND' or any(m == 'LAND' for m in self.mode.values())
            else ('HOLD' if self.swarm_mode == 'HOLD' else inp.phase)
        )
        resume_ok = (
            self.swarm_mode == 'HOLD'
            and self._clear_since is not None
            and t - self._clear_since >= c.clear_dwell_s
            and not any(m == 'LAND' for m in self.mode.values())
        )
        return SupervisorDecision(
            self.swarm_mode, dict(self.mode), over, set(self.disarmed), mode_phase, new, resume_ok
        )

    # External interface commanding the entire swarm to transition to position HOLD mode.
    def request_hold(self, t, estimates, reason):
        """Mission manager / executive asks for a swarm HOLD (planner fault, controller block, timeout)."""
        rec = self._log(t, None, 'EXTERNAL_HOLD', 'HOLD', reason)
        if self.swarm_mode == 'CONTINUE':
            self.swarm_mode = 'HOLD'
            self._hold_since = t
            self._clear_since = t
            self.stats['hold_events'] += 1
            for d in self.ids:
                if self.mode[d] == 'NOMINAL':
                    self._to_hold(t, d, estimates[d])
        return rec

    # External interface commanding specified drones or the entire swarm to execute controlled landing.
    def request_land(self, t, estimates, reason, drones=None):
        """Land (and disarm at touchdown) the given drones, or all flying ones."""
        rec = self._log(t, None if drones is None else ','.join(drones), 'LAND_REQUEST', 'LAND', reason)
        targets = (
            [d for d in self.ids if self.mode[d] in ('NOMINAL', 'HOLD')]
            if drones is None
            else [d for d in drones if self.mode[d] in ('NOMINAL', 'HOLD')]
        )
        if drones is None:
            self.swarm_mode = 'LAND'
        elif self.swarm_mode == 'CONTINUE':
            self.swarm_mode = 'HOLD'
            self._hold_since = t
            self._clear_since = None
            self.stats['hold_events'] += 1
        for d in targets:
            self._to_land(t, d, estimates[d])
        if self.swarm_mode == 'HOLD':
            for d in self.ids:
                if self.mode[d] == 'NOMINAL':
                    self._to_hold(t, d, estimates[d])
        return rec

    # Resumes nominal mission execution from HOLD after replanning and clearing conditions.
    def release_hold(self):
        """Executive calls this after it has re-planned (resume_after_hold) successfully."""
        if self.swarm_mode == 'HOLD':
            self.swarm_mode = 'CONTINUE'
            for d in self.ids:
                if self.mode[d] == 'HOLD':
                    self.mode[d] = 'NOMINAL'
            self._hold_since = None
            self._clear_since = None
            self._latched = {k for k in self._latched if k[1] in ('SWARM_LAND',)}
