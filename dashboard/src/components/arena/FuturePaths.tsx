import { useMemo, useRef } from 'react';
import { useFrame } from '@react-three/fiber';
import * as THREE from 'three';
import type { Vec3 } from '../../data/types';
import { useClock } from '../../playback/hooks';
import { UI } from '../../theme';

const bg = new THREE.Color(UI.bg);
const MAX_POINTS = 128;

/**
 * 2026-12-05 (tag futurepath): each drone's PREDICTED path ahead (model.futureAt), a dashed line in the drone's colour
 * that starts at the drone's commanded position and fades out towards the end of the horizon. Display only.
 */
export function FuturePaths({
  ids,
  colors,
  futureAt,
}: {
  ids: string[];
  colors: string[];
  futureAt: (id: string, t: number) => Vec3[] | null;
}) {
  const clock = useClock();
  const lines = useMemo(
    () =>
      ids.map((_, i) => {
        const geo = new THREE.BufferGeometry();
        geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(MAX_POINTS * 3), 3));
        geo.setAttribute('color', new THREE.BufferAttribute(new Float32Array(MAX_POINTS * 3), 3));
        const mat = new THREE.LineDashedMaterial({
          vertexColors: true,
          transparent: true,
          depthWrite: false,
          toneMapped: false,
          dashSize: 0.05,
          gapSize: 0.035,
        });
        const line = new THREE.Line(geo, mat);
        line.frustumCulled = false;
        return { line, color: new THREE.Color(colors[i % colors.length]!) };
      }),
    [ids, colors],
  );

  const last = useRef<{ t: number; futureAt: unknown } | null>(null);
  useFrame(() => {
    const t = clock.getTime();
    if (last.current && last.current.t === t && last.current.futureAt === futureAt) return;
    last.current = { t, futureAt };
    ids.forEach((id, i) => {
      const { line, color } = lines[i]!;
      const pts = futureAt(id, t);
      const n = pts ? Math.min(MAX_POINTS, pts.length) : 0;
      line.visible = n >= 2;
      if (n < 2) return;
      const pos = line.geometry.getAttribute('position') as THREE.BufferAttribute;
      const col = line.geometry.getAttribute('color') as THREE.BufferAttribute;
      for (let k = 0; k < n; k++) {
        const p = pts![k]!;
        const f = 0.85 * (1 - k / (n - 1)) ** 1.2; // bright at the drone, gone at the horizon
        pos.setXYZ(k, p.x, Math.max(p.z, 0), -p.y); // flight (x, y, z) -> scene (x, z, -y)
        col.setXYZ(k, bg.r + (color.r - bg.r) * f, bg.g + (color.g - bg.g) * f, bg.b + (color.b - bg.b) * f);
      }
      line.geometry.setDrawRange(0, n);
      pos.needsUpdate = true;
      col.needsUpdate = true;
      line.computeLineDistances();
    });
  });

  return (
    <group>
      {lines.map((l, i) => (
        <primitive key={ids[i]} object={l.line} />
      ))}
    </group>
  );
}
