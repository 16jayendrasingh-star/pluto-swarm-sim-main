/**
 * The wave ribbon through the drones' COMMANDED positions, shared by the simulator and hardware views
 * (2026-12-05, tag wavelook).
 *
 * The planner's height reference is z_j(t) = h + A sin(w t - 2 pi c j / n) (planner/mission.py), j = slot, n = drones,
 * c = wavelengths across the formation. Between the drones the ribbon is therefore drawn as that sine:
 *  - circle: z(theta) = h + a cos(c theta) + b sin(c theta), fitted to the drones' commands;
 *  - line:   z(s) = h + a cos(k s) + b sin(k s), k = 2 pi c / (n * mean gap), s = position along the line.
 * The fit is only used when it passes within 3 cm of every drone; otherwise a smooth (cosine) blend between
 * neighbours is drawn. Nothing is drawn beyond the end drones of a line.
 */
import type { Vec3 } from '../data/types';
import { fitCircle, ringHeight } from '../sim/analysis';
import type { RibbonShape } from './model';

const FIT_MAX_RESID_M = 0.03;

export interface RibbonOptions {
  /** Wavelengths across the formation (mission.yaml wave.wavelengths_across_formation), default 1. */
  wavelengths?: number;
  /** Circle used when the drones do not give a good circle fit (e.g. the params file's circle). */
  fallbackCircle?: { cx: number; cy: number; r: number };
  /** Line axis from the params file; default: the longer extent of the drones. */
  lineAxis?: 'x' | 'y';
  points?: number;
}

function solve3(A: number[][], b: number[]): number[] | null {
  const m = A.map((r, i) => [...r, b[i]!]);
  for (let c = 0; c < 3; c++) {
    let p = c;
    for (let r = c + 1; r < 3; r++) if (Math.abs(m[r]![c]!) > Math.abs(m[p]![c]!)) p = r;
    if (Math.abs(m[p]![c]!) < 1e-9) return null;
    [m[c], m[p]] = [m[p]!, m[c]!];
    for (let r = 0; r < 3; r++) {
      if (r === c) continue;
      const f = m[r]![c]! / m[c]![c]!;
      for (let k = c; k < 4; k++) m[r]![k]! -= f * m[c]![k]!;
    }
  }
  return [0, 1, 2].map((i) => m[i]![3]! / m[i]![i]!);
}

/** Height along a line: sine fit with wavenumber k, else a smooth blend between neighbours. */
export function lineHeight(s: number[], zs: number[], k: number): (u: number) => number {
  const n = s.length;
  if (n >= 4 && k > 0) {
    const rows = s.map((u) => [1, Math.cos(k * u), Math.sin(k * u)]);
    const AtA = [0, 1, 2].map((i) => [0, 1, 2].map((j) => rows.reduce((acc, r) => acc + r[i]! * r[j]!, 0)));
    const AtB = [0, 1, 2].map((i) => rows.reduce((acc, r, q) => acc + r[i]! * zs[q]!, 0));
    const sol = solve3(AtA, AtB);
    if (sol) {
      const [h, a, b] = sol as [number, number, number];
      const worst = Math.max(...rows.map((r, q) => Math.abs(h + a * r[1]! + b * r[2]! - zs[q]!)));
      if (worst < FIT_MAX_RESID_M) return (u) => h + a * Math.cos(k * u) + b * Math.sin(k * u);
    }
  }
  return (u) => {
    if (n === 1 || u <= s[0]!) return zs[0]!;
    for (let q = 0; q < n - 1; q++) {
      if (u <= s[q + 1]!) {
        const w = (u - s[q]!) / (s[q + 1]! - s[q]! || 1);
        return zs[q]! + (zs[q + 1]! - zs[q]!) * (0.5 - 0.5 * Math.cos(Math.PI * w));
      }
    }
    return zs[n - 1]!;
  };
}

export function waveRibbon(
  pts: { i: number; p: Vec3 }[],
  task: string | null | undefined,
  t: number,
  level: number,
  o: RibbonOptions = {},
): RibbonShape | null {
  if (pts.length < 2 || task === 'hover') return null;
  const N = o.points ?? 241;
  const cyc = o.wavelengths && o.wavelengths > 0 ? o.wavelengths : 1;

  if (task?.includes('circle')) {
    const fit = pts.length >= 3 ? fitCircle(pts.map((q) => q.p)) : null;
    const c = fit && fit.r > 0.2 && fit.r < 6 ? fit : o.fallbackCircle;
    if (c) {
      const ang = pts.map((q) => Math.atan2(q.p.y - c.cy, q.p.x - c.cx));
      const zAt = ringHeight(ang, pts.map((q) => q.p.z), cyc);
      const order = pts
        .map((q, k) => ({ i: q.i, a: ((ang[k]! % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI) }))
        .sort((a, b) => a.a - b.a);
      const points: Vec3[] = [];
      const blend: [number, number, number][] = [];
      for (let k = 0; k < N; k++) {
        const th = (k / (N - 1)) * 2 * Math.PI;
        points.push({ x: c.cx + c.r * Math.cos(th), y: c.cy + c.r * Math.sin(th), z: zAt(th) });
        let j = order.length - 1;
        for (let m = 0; m < order.length; m++) if (order[m]!.a <= th) j = m;
        const a = order[j]!;
        const b = order[(j + 1) % order.length]!;
        const a0 = a.a > th ? a.a - 2 * Math.PI : a.a;
        let b0 = b.a;
        while (b0 <= a0) b0 += 2 * Math.PI;
        blend.push([a.i, b.i, Math.min(1, Math.max(0, (th - a0) / (b0 - a0)))]);
      }
      return { points, slot: [], blend, closed: true, level, twistPhase: t * 0.5 };
    }
  }

  // line: ordered along its axis, sine (or smooth blend) in between
  let axis = o.lineAxis;
  if (!axis) {
    const xs = pts.map((q) => q.p.x);
    const ys = pts.map((q) => q.p.y);
    axis = Math.max(...xs) - Math.min(...xs) >= Math.max(...ys) - Math.min(...ys) ? 'x' : 'y';
  }
  const along = (p: Vec3) => (axis === 'x' ? p.x : p.y);
  const sorted = [...pts].sort((a, b) => along(a.p) - along(b.p));
  const s = sorted.map((q) => along(q.p));
  const n = sorted.length;
  const gap = (s[n - 1]! - s[0]!) / (n - 1);
  const zAt = lineHeight(s, sorted.map((q) => q.p.z), gap > 0.05 ? (2 * Math.PI * cyc) / (n * gap) : 0);
  const points: Vec3[] = [];
  const blend: [number, number, number][] = [];
  for (let k = 0; k < N; k++) {
    const u = s[0]! + ((s[n - 1]! - s[0]!) * k) / (N - 1);
    let q = 0;
    while (q < n - 2 && u > s[q + 1]!) q++;
    const a = sorted[q]!;
    const b = sorted[q + 1]!;
    const w = Math.min(1, Math.max(0, (u - s[q]!) / (s[q + 1]! - s[q]! || 1)));
    // across-line position interpolated between the two neighbours
    points.push({
      x: axis === 'x' ? u : a.p.x + (b.p.x - a.p.x) * w,
      y: axis === 'y' ? u : a.p.y + (b.p.y - a.p.y) * w,
      z: zAt(u),
    });
    blend.push([a.i, b.i, w]);
  }
  return { points, slot: [], blend, closed: false, level, twistPhase: t * 0.5 };
}
