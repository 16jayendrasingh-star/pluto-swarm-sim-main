import { useMemo, useRef } from 'react';
import { useFrame } from '@react-three/fiber';
import * as THREE from 'three';
import { useClock } from '../../playback/hooks';
import type { TelemetryModel } from '../../telemetry/model';
import { DRONE_COLORS } from '../../theme';

const MAX_POINTS = 321;
const STRANDS = 11;
/** Height of the glowing curtain under the ribbon [m] (tag wavelook). */
const CURTAIN_M = 0.45;

/**
 * The planned wave: a bundle of additive strands plus two soft bands. This is the only glowing
 * element in the scene. It passes through every drone's COMMANDED position, so any gap between a
 * model and the ribbon is tracking error. The shape comes from the model (sample formation state,
 * or the simulator's commanded positions).
 */
export function WaveRibbon({ model }: { model: TelemetryModel }) {
  const clock = useClock();
  const n = model.droneIds.length;
  const ribbonAt = model.ribbonAt;
  const group = useRef<THREE.Group>(null);

  const parts = useMemo(() => {
    const palette = Array.from({ length: Math.max(1, n) }, (_, i) => new THREE.Color(DRONE_COLORS[i % DRONE_COLORS.length]!));
    const strands = Array.from({ length: STRANDS }, (_, i) => {
      const s = (i / (STRANDS - 1)) * 2 - 1; // -1..1 across the bundle
      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(MAX_POINTS * 3), 3));
      geo.setAttribute('color', new THREE.BufferAttribute(new Float32Array(MAX_POINTS * 3), 3));
      const mat = new THREE.LineBasicMaterial({
        vertexColors: true,
        transparent: true,
        blending: THREE.AdditiveBlending,
        depthWrite: false,
        toneMapped: false,
      });
      const line = new THREE.Line(geo, mat);
      line.frustumCulled = false;
      return { s, line, weight: 1 - 0.65 * Math.abs(s) };
    });
    const bands = [0.13, 0.055].map((width, i) => {
      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(MAX_POINTS * 2 * 3), 3));
      geo.setAttribute('color', new THREE.BufferAttribute(new Float32Array(MAX_POINTS * 2 * 3), 3));
      const idx: number[] = [];
      for (let k = 0; k < MAX_POINTS - 1; k++) {
        const a = k * 2;
        idx.push(a, a + 1, a + 2, a + 1, a + 3, a + 2);
      }
      geo.setIndex(idx);
      const mat = new THREE.MeshBasicMaterial({
        vertexColors: true,
        transparent: true,
        opacity: i === 0 ? 0.13 : 0.22,
        blending: THREE.AdditiveBlending,
        depthWrite: false,
        side: THREE.DoubleSide,
        toneMapped: false,
      });
      const mesh = new THREE.Mesh(geo, mat);
      mesh.frustumCulled = false;
      return { width, mesh };
    });
    // tag wavelook: a glowing curtain hanging from the ribbon, fading to nothing towards the floor, so the wave
    // reads as a moving surface (additive: black = invisible)
    const cgeo = new THREE.BufferGeometry();
    cgeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(MAX_POINTS * 2 * 3), 3));
    cgeo.setAttribute('color', new THREE.BufferAttribute(new Float32Array(MAX_POINTS * 2 * 3), 3));
    const cidx: number[] = [];
    for (let k = 0; k < MAX_POINTS - 1; k++) {
      const a = k * 2;
      cidx.push(a, a + 1, a + 2, a + 1, a + 3, a + 2);
    }
    cgeo.setIndex(cidx);
    const curtain = new THREE.Mesh(
      cgeo,
      new THREE.MeshBasicMaterial({
        vertexColors: true,
        transparent: true,
        opacity: 0.35,
        blending: THREE.AdditiveBlending,
        depthWrite: false,
        side: THREE.DoubleSide,
        toneMapped: false,
      }),
    );
    curtain.frustumCulled = false;
    return { palette, strands, bands, curtain };
  }, [n]);

  useFrame(() => {
    const shape = ribbonAt(clock.getTime());
    const count = shape ? Math.min(MAX_POINTS, shape.points.length) : 0;
    if (group.current) group.current.visible = count >= 2;
    if (!shape || count < 2) return;
    const col = new THREE.Color();
    const tmp = new THREE.Color();
    const { level } = shape;
    const pal = parts.palette;
    const np = pal.length;
    // tag wavelook: crests glow brighter and whiter, troughs dim, so the travelling crest is easy to follow
    let zMean = 0;
    for (let k = 0; k < count; k++) zMean += shape.points[k]!.z;
    zMean /= count;
    let zAmp = 0;
    for (let k = 0; k < count; k++) zAmp = Math.max(zAmp, Math.abs(shape.points[k]!.z - zMean));
    const ampScale = Math.max(zAmp, 0.06); // a flat ring (hover, < 6 cm) stays evenly lit
    const white = new THREE.Color(1, 1, 1);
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
      col.lerp(white, 0.45 * Math.max(0, h) ** 2).multiplyScalar(0.7 + 0.45 * h);
      // curtain: hangs CURTAIN_M below the ribbon, bright at the top, fading out
      const top = Math.max(p.z, 0);
      cpos.setXYZ(k * 2, p.x, top, -p.y);
      cpos.setXYZ(k * 2 + 1, p.x, Math.max(0, top - CURTAIN_M), -p.y);
      const cl = 0.3 * level;
      ccol.setXYZ(k * 2, col.r * cl, col.g * cl, col.b * cl);
      ccol.setXYZ(k * 2 + 1, 0, 0, 0);
      const u = (k / (count - 1)) * Math.PI * 2;
      const twist = 2 * u + shape.twistPhase;

      for (const st of parts.strands) {
        // strands fan out mostly vertically, twisting slowly along the path
        const off = 0.025 * st.s * Math.cos(twist);
        const dz = 0.045 * st.s * Math.sin(twist) + 0.012 * st.s;
        const pos = st.line.geometry.getAttribute('position') as THREE.BufferAttribute;
        const c = st.line.geometry.getAttribute('color') as THREE.BufferAttribute;
        // flight (x, y, z) -> scene (x, z, -y)
        pos.setXYZ(k, p.x + off * nx, p.z + dz, -(p.y + off * ny));
        const b = st.weight * level;
        c.setXYZ(k, col.r * b, col.g * b, col.b * b);
      }
      for (const band of parts.bands) {
        const pos = band.mesh.geometry.getAttribute('position') as THREE.BufferAttribute;
        const c = band.mesh.geometry.getAttribute('color') as THREE.BufferAttribute;
        const half = band.width / 2;
        pos.setXYZ(k * 2, p.x, p.z - half, -p.y);
        pos.setXYZ(k * 2 + 1, p.x, p.z + half, -p.y);
        c.setXYZ(k * 2, col.r * level, col.g * level, col.b * level);
        c.setXYZ(k * 2 + 1, col.r * level, col.g * level, col.b * level);
      }
    }
    for (const st of parts.strands) {
      st.line.geometry.setDrawRange(0, count);
      st.line.geometry.getAttribute('position').needsUpdate = true;
      st.line.geometry.getAttribute('color').needsUpdate = true;
    }
    parts.curtain.geometry.setDrawRange(0, (count - 1) * 6);
    cpos.needsUpdate = true;
    ccol.needsUpdate = true;
    for (const band of parts.bands) {
      band.mesh.geometry.setDrawRange(0, (count - 1) * 6);
      band.mesh.geometry.getAttribute('position').needsUpdate = true;
      band.mesh.geometry.getAttribute('color').needsUpdate = true;
    }
  });

  return (
    <group ref={group}>
      <primitive object={parts.curtain} />
      {parts.bands.map((b, i) => (
        <primitive key={`b${i}`} object={b.mesh} />
      ))}
      {parts.strands.map((s, i) => (
        <primitive key={`s${i}`} object={s.line} />
      ))}
    </group>
  );
}
