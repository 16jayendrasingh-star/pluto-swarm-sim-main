import { useMemo, useRef } from 'react';
import { useFrame } from '@react-three/fiber';
import * as THREE from 'three';
import type { Vec3 } from '../../data/types';
import { useClock } from '../../playback/hooks';
import { UI } from '../../theme';
import { smoothPath } from '../../telemetry/futurePath';

const bg = new THREE.Color(UI.bg);

/** Length of the trail [s]: one wave period of mission.yaml (6 s). */
export const TRAIL_SECONDS = 6;
const SAMPLES = 121;
/** tag futurepath: faint smoothed copy of the trail, centred moving average of +-SMOOTH_HALF samples (+-0.5 s). */
const SMOOTH_HALF = 10;
const SMOOTH_LEVEL = 0.38;

/**
 * 2026-12-05 (tag wavelook): each drone's own path over the last TRAIL_SECONDS, sampled from the same bodyAt the model
 * uses (simulator: ground truth; hardware: estimate). On a rotating circle the path is the wave each drone really flew.
 * Fades with age (normal blending: only the wave ring glows); gaps in the data stay gaps (the line is cut there).
 */
export function DroneTrails({ ids, colors, bodyAt }: { ids: string[]; colors: string[]; bodyAt: (id: string, t: number) => Vec3 | null }) {
  const clock = useClock();
  const lines = useMemo(
    () =>
      ids.map((_, i) => {
        const geo = new THREE.BufferGeometry();
        geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(SAMPLES * 2 * 3), 3));
        geo.setAttribute('color', new THREE.BufferAttribute(new Float32Array(SAMPLES * 2 * 3), 3));
        const mat = new THREE.LineBasicMaterial({
          vertexColors: true,
          transparent: true,
          depthWrite: false,
          toneMapped: false,
        });
        const seg = new THREE.LineSegments(geo, mat);
        seg.frustumCulled = false;
        const sgeo = new THREE.BufferGeometry();
        sgeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(SAMPLES * 2 * 3), 3));
        sgeo.setAttribute('color', new THREE.BufferAttribute(new Float32Array(SAMPLES * 2 * 3), 3));
        const smooth = new THREE.LineSegments(sgeo, mat.clone());
        smooth.frustumCulled = false;
        return { seg, smooth, color: new THREE.Color(colors[i % colors.length]!) };
      }),
    [ids, colors],
  );

  const last = useRef<{ t: number; bodyAt: unknown } | null>(null);
  useFrame(() => {
    const t = clock.getTime();
    if (last.current && last.current.t === t && last.current.bodyAt === bodyAt) return; // paused, same data: keep it
    last.current = { t, bodyAt };
    const dt = TRAIL_SECONDS / (SAMPLES - 1);
    ids.forEach((id, i) => {
      const { seg, smooth, color } = lines[i]!;
      const pos = seg.geometry.getAttribute('position') as THREE.BufferAttribute;
      const col = seg.geometry.getAttribute('color') as THREE.BufferAttribute;
      const raw: (Vec3 | null)[] = [];
      for (let k = 0; k < SAMPLES; k++) raw.push(bodyAt(id, t - k * dt));
      // a jump > 0.5 m between samples is a gap: cut the line there (raw and smoothed)
      const linked = raw.map((p, k) => {
        const q = k > 0 ? raw[k - 1] : null;
        return !!(p && q && Math.hypot(p.x - q.x, p.y - q.y, p.z - q.z) < 0.5);
      });
      const sm = smoothPath(raw, SMOOTH_HALF);
      const spos = smooth.geometry.getAttribute('position') as THREE.BufferAttribute;
      const scol = smooth.geometry.getAttribute('color') as THREE.BufferAttribute;
      let sv = 0;
      for (let k = 1; k < SAMPLES; k++) {
        const a = sm[k - 1];
        const b = sm[k];
        if (!a || !b || !linked[k]) continue;
        const fa = SMOOTH_LEVEL * (1 - (k - 1) / SAMPLES) ** 1.5;
        const fb = SMOOTH_LEVEL * (1 - k / SAMPLES) ** 1.5;
        spos.setXYZ(sv, a.x, Math.max(a.z, 0), -a.y);
        scol.setXYZ(sv++, bg.r + (color.r - bg.r) * fa, bg.g + (color.g - bg.g) * fa, bg.b + (color.b - bg.b) * fa);
        spos.setXYZ(sv, b.x, Math.max(b.z, 0), -b.y);
        scol.setXYZ(sv++, bg.r + (color.r - bg.r) * fb, bg.g + (color.g - bg.g) * fb, bg.b + (color.b - bg.b) * fb);
      }
      smooth.geometry.setDrawRange(0, sv);
      spos.needsUpdate = true;
      scol.needsUpdate = true;
      let prev: Vec3 | null = null;
      let v = 0;
      for (let k = 0; k < SAMPLES; k++) {
        const p = raw[k] ?? null;
        if (p && prev && linked[k]) {
          const fa = (1 - (k - 1) / SAMPLES) ** 1.5;
          const fb = (1 - k / SAMPLES) ** 1.5;
          pos.setXYZ(v, prev.x, Math.max(prev.z, 0), -prev.y);
          col.setXYZ(v++, bg.r + (color.r - bg.r) * fa, bg.g + (color.g - bg.g) * fa, bg.b + (color.b - bg.b) * fa);
          pos.setXYZ(v, p.x, Math.max(p.z, 0), -p.y);
          col.setXYZ(v++, bg.r + (color.r - bg.r) * fb, bg.g + (color.g - bg.g) * fb, bg.b + (color.b - bg.b) * fb);
        }
        prev = p;
      }
      seg.geometry.setDrawRange(0, v);
      pos.needsUpdate = true;
      col.needsUpdate = true;
    });
  });

  return (
    <group>
      {lines.map((l, i) => (
        <group key={ids[i]}>
          <primitive object={l.smooth} />
          <primitive object={l.seg} />
        </group>
      ))}
    </group>
  );
}
