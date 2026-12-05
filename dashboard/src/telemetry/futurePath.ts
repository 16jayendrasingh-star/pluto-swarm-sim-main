/**
 * Predicted path of one drone over the next few seconds (2026-12-05, tag futurepath). Display only.
 *
 * /swarm/desired_trajectory carries ONE setpoint per drone (no horizon), so the future is extrapolated with the
 * planner's closed-form circle wave (planner/mission.py _wave_reference):
 *   theta(t) = theta0 + 2 pi j / n + Omega t,      Omega = +-2 pi / rotation period
 *   z(t)     = h + A sin(w t - 2 pi c j / n),      w = 2 pi / wave period
 * The curve is anchored at the drone's CURRENT command: its angle and radius around the circle centre, and its wave
 * phase solved from the commanded height (rising or falling from the command a moment earlier). The rotation sense
 * comes from the commands too. Phase-sync corrections and the ramp-up / ramp-down envelope are not known ahead, so
 * the curve is exact at the drone and approximate further out. Line formations have no horizontal motion: nothing is
 * drawn for them.
 */
import type { Vec3 } from '../data/types';

export interface FutureWave {
  center: { cx: number; cy: number };
  hoverZ: number;
  amplitudeM: number;
  periodS: number;
  /** null: the circle does not rotate. */
  rotationPeriodS: number | null;
}

/** Seconds ahead to draw: one wave period, capped. */
export function futureHorizonS(w: FutureWave): number {
  return Math.min(Math.max(w.periodS, 2), 10);
}

/**
 * now / before: the drone's commanded position at t and at t - dt (dt > 0). Returns `samples` points from now to
 * now + horizon, or null when the drone is not on a usable circle.
 */
export function predictCirclePath(now: Vec3, before: Vec3, dt: number, w: FutureWave, samples = 90): Vec3[] | null {
  const dx = now.x - w.center.cx;
  const dy = now.y - w.center.cy;
  const r = Math.hypot(dx, dy);
  if (r < 0.15 || dt <= 0) return null;
  const th0 = Math.atan2(dy, dx);
  const thB = Math.atan2(before.y - w.center.cy, before.x - w.center.cx);
  let dth = th0 - thB;
  dth = Math.atan2(Math.sin(dth), Math.cos(dth));
  const omegaParam = w.rotationPeriodS ? (2 * Math.PI) / w.rotationPeriodS : 0;
  // rotation sense from the commands; a circle that is not (yet) turning stays put
  const omega = Math.abs(dth / dt) < 0.02 ? 0 : Math.sign(dth) * omegaParam;

  const A = w.amplitudeM;
  const wv = (2 * Math.PI) / w.periodS;
  let phi = 0;
  let amp = 0;
  if (A > 1e-3 && w.periodS > 0) {
    const s = Math.max(-1, Math.min(1, (now.z - w.hoverZ) / A));
    // two phases give this height (rising / falling): keep the one that also matches the earlier command
    // (a plain "rising or falling" test picks the wrong one when the window spans a crest)
    const p1 = Math.asin(s);
    const p2 = Math.PI - p1;
    const miss = (p: number) => Math.abs(w.hoverZ + A * Math.sin(p - wv * dt) - before.z);
    phi = miss(p1) <= miss(p2) ? p1 : p2;
    amp = A;
  }
  const zOff = amp ? now.z - (w.hoverZ + amp * Math.sin(phi)) : 0; // 0 unless clipped (ramp, offsets)

  const H = futureHorizonS(w);
  const out: Vec3[] = [];
  for (let k = 0; k < samples; k++) {
    const tau = (H * k) / (samples - 1);
    const th = th0 + omega * tau;
    const z = amp ? w.hoverZ + zOff * Math.exp(-tau) + amp * Math.sin(phi + wv * tau) : now.z;
    out.push({ x: w.center.cx + r * Math.cos(th), y: w.center.cy + r * Math.sin(th), z });
  }
  return out;
}

/** Centred moving average over a window of `half` samples on each side (ends use what exists). */
export function smoothPath(pts: (Vec3 | null)[], half: number): (Vec3 | null)[] {
  return pts.map((p, i) => {
    if (!p) return null;
    let sx = 0;
    let sy = 0;
    let sz = 0;
    let n = 0;
    for (let k = i - half; k <= i + half; k++) {
      const q = pts[k];
      if (!q) continue;
      sx += q.x;
      sy += q.y;
      sz += q.z;
      n++;
    }
    return { x: sx / n, y: sy / n, z: sz / n };
  });
}
