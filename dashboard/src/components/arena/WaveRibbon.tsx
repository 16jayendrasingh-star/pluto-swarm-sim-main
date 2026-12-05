import { useMemo, useRef } from 'react';
import { useFrame } from '@react-three/fiber';
import * as THREE from 'three';
import { useClock } from '../../playback/hooks';
import type { TelemetryModel } from '../../telemetry/model';
import { DRONE_COLORS } from '../../theme';

const MAX_POINTS = 321;
/** Core: three tight strands read as one crisp ~1.5 cm line at arena scale. */
const CORE_OFFSETS = [-0.006, 0, 0.006];
/** One soft halo band around the core (the only glow in the UI). */
const HALO_WIDTH_M = 0.05;
const HALO_OPACITY = 0.18;
/** Height of the faint curtain under the ribbon [m]. */
const CURTAIN_M = 0.35;
const CURTAIN_OPACITY = 0.22;

/**
 * The planned wave: a crisp core line with one soft halo and a faint curtain below. This is the only glowing
 * element in the scene. It passes through every drone's COMMANDED position, so any gap between a model and the
 * ribbon is tracking error. Crests are slightly brighter, so the travelling crest is easy to follow.
 * (audit fix 2026-12-05: "neat glow" — the fanned, twisting 11-strand bundle and the wide outer band are gone;
 * no per-frame allocations.)
 */
export function WaveRibbon({ model }: { model: TelemetryModel }) {
  const clock = useClock();
  const n = model.droneIds.length;
  const ribbonAt = model.ribbonAt;
  const group = useRef<THREE.Group>(null);

  const parts = useMemo(() => {
    const palette = Array.from({ length: Math.max(1, n) }, (_, i) => new THREE.Color(DRONE_COLORS[i % DRONE_COLORS.length]!));
    const strip = (opacity: number) => {
      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(MAX_POINTS * 2 * 3), 3));
      geo.setAttribute('color', new THREE.BufferAttribute(new Float32Array(MAX_POINTS * 2 * 3), 3));
      const idx: number[] = [];
      for (let k = 0; k < MAX_POINTS - 1; k++) {
        const a = k * 2;
        idx.push(a, a + 1, a + 2, a + 1, a + 3, a + 2);
      }
      geo.setIndex(idx);
      const mesh = new THREE.Mesh(
        geo,
        new THREE.MeshBasicMaterial({
          vertexColors: true,
          transparent: true,
          opacity,
          blending: THREE.AdditiveBlending,
          depthWrite: false,
          side: THREE.DoubleSide,
          toneMapped: false,
        }),
      );
      mesh.frustumCulled = false;
      return mesh;
    };
    const core = CORE_OFFSETS.map((off) => {
      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(MAX_POINTS * 3), 3));
      geo.setAttribute('color', new THREE.BufferAttribute(new Float32Array(MAX_POINTS * 3), 3));
      const line = new THREE.Line(
        geo,
        new THREE.LineBasicMaterial({ vertexColors: true, transparent: true, depthWrite: false, toneMapped: false }),
      );
      line.frustumCulled = false;
      return { off, line, weight: off === 0 ? 1 : 0.7 };
    });
    return {
      palette,
      core,
      halo: strip(HALO_OPACITY),
      curtain: strip(CURTAIN_OPACITY),
      col: new THREE.Color(),
      tmp: new THREE.Color(),
      white: new THREE.Color(1, 1, 1),
    };
  }, [n]);

  useFrame(() => {
    const shape = ribbonAt(clock.getTime());
    const count = shape ? Math.min(MAX_POINTS, shape.points.length) : 0;
    if (group.current) group.current.visible = count >= 2;
    if (!shape || count < 2) return;
    const { level } = shape;
    const { palette: pal, col, tmp, white } = parts;
    const np = pal.length;
    let zMean = 0;
    for (let k = 0; k < count; k++) zMean += shape.points[k]!.z;
    zMean /= count;
    let zAmp = 0;
    for (let k = 0; k < count; k++) zAmp = Math.max(zAmp, Math.abs(shape.points[k]!.z - zMean));
    const ampScale = Math.max(zAmp, 0.06); // a flat ring (hover, < 6 cm) stays evenly lit
    const hpos = parts.halo.geometry.getAttribute('position') as THREE.BufferAttribute;
    const hcol = parts.halo.geometry.getAttribute('color') as THREE.BufferAttribute;
    const cpos = parts.curtain.geometry.getAttribute('position') as THREE.BufferAttribute;
    const ccol = parts.curtain.geometry.getAttribute('color') as THREE.BufferAttribute;

    for (let k = 0; k < count; k++) {
      const p = shape.points[k]!;
      const prev = shape.points[Math.max(0, k - 1)]!;
      const next = shape.points[Math.min(count - 1, k + 1)]!;
      // horizontal normal of the path (radial on a ring)
      let nx = next.y - prev.y;
      let ny = -(next.x - prev.x);
      const nl = Math.hypot(nx, ny) || 1;
      nx /= nl;
      ny /= nl;
      let i0: number;
      let i1: number;
      let frac: number;
      const bl = shape.blend?.[k];
      if (bl) {
        [i0, i1, frac] = bl;
        i0 %= np;
        i1 %= np;
      } else {
        const sp = shape.slot[k] ?? 0;
        i0 = ((Math.floor(sp) % np) + np) % np;
        i1 = shape.closed ? (i0 + 1) % np : Math.min(np - 1, i0 + 1);
        frac = sp - Math.floor(sp);
      }
      const w = frac * frac * (3 - 2 * frac);
      col.copy(pal[i0]!).lerp(tmp.copy(pal[i1]!), w);
      const h = (p.z - zMean) / ampScale; // -1 trough .. +1 crest
      col.lerp(white, 0.3 * Math.max(0, h) ** 2).multiplyScalar(0.8 + 0.25 * h);

      for (const c of parts.core) {
        const pos = c.line.geometry.getAttribute('position') as THREE.BufferAttribute;
        const cc = c.line.geometry.getAttribute('color') as THREE.BufferAttribute;
        // flight (x, y, z) -> scene (x, z, -y); the side strands sit just above/below and beside the centre one
        pos.setXYZ(k, p.x + c.off * nx, p.z + c.off * 0.6, -(p.y + c.off * ny));
        const b = c.weight * level;
        cc.setXYZ(k, col.r * b, col.g * b, col.b * b);
      }
      const half = HALO_WIDTH_M / 2;
      hpos.setXYZ(k * 2, p.x, p.z - half, -p.y);
      hpos.setXYZ(k * 2 + 1, p.x, p.z + half, -p.y);
      hcol.setXYZ(k * 2, col.r * level, col.g * level, col.b * level);
      hcol.setXYZ(k * 2 + 1, col.r * level, col.g * level, col.b * level);

      const top = Math.max(p.z, 0);
      cpos.setXYZ(k * 2, p.x, top, -p.y);
      cpos.setXYZ(k * 2 + 1, p.x, Math.max(0, top - CURTAIN_M), -p.y);
      ccol.setXYZ(k * 2, col.r * level, col.g * level, col.b * level);
      ccol.setXYZ(k * 2 + 1, 0, 0, 0);
    }
    for (const c of parts.core) {
      c.line.geometry.setDrawRange(0, count);
      c.line.geometry.getAttribute('position').needsUpdate = true;
      c.line.geometry.getAttribute('color').needsUpdate = true;
    }
    for (const m of [parts.halo, parts.curtain]) {
      m.geometry.setDrawRange(0, (count - 1) * 6);
      m.geometry.getAttribute('position').needsUpdate = true;
      m.geometry.getAttribute('color').needsUpdate = true;
    }
  });

  return (
    <group ref={group}>
      <primitive object={parts.curtain} />
      <primitive object={parts.halo} />
      {parts.core.map((c, i) => (
        <primitive key={`c${i}`} object={c.line} />
      ))}
    </group>
  );
}
