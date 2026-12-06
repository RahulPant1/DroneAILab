// 🎯 Chase in the 3D world (inside the ENU group: x east, y north, z up): the target (a walker, a cyclist or a red
// car) on the road, where the drone's TRACKER thinks it is (a ring: green = sees it, yellow = guessing, red = lost),
// its prediction for the next 3 s (dots), and a "lock" line from the drone while the camera sees it.

import { useFrame } from '@react-three/fiber';
import { useMemo, useRef } from 'react';
import * as THREE from 'three';
import { sim, useThrottledState, type ChaseStatus } from './sim';

const STATE_COLOUR: Record<string, string> = { tracking: '#06d6a0', coasting: '#ffd166', lost: '#ef476f', searching: '#8a94a8' };
const RED = '#d62828';

function Car() {
  return (
    <group>
      <mesh position={[0, 0, 0.6]}>
        <boxGeometry args={[4.2, 1.8, 0.75]} />
        <meshStandardMaterial color={RED} roughness={0.45} />
      </mesh>
      <mesh position={[-0.2, 0, 1.2]}>
        <boxGeometry args={[2.2, 1.6, 0.55]} />
        <meshStandardMaterial color="#9b1c1c" roughness={0.3} />
      </mesh>
      <mesh position={[0.95, 0, 1.2]}>
        <boxGeometry args={[0.1, 1.5, 0.45]} />
        <meshStandardMaterial color="#9fd3ff" emissive="#335" />
      </mesh>
      {[[1.35, 0.85], [1.35, -0.85], [-1.35, 0.85], [-1.35, -0.85]].map(([x, y]) => (
        <mesh key={`${x}${y}`} position={[x, y, 0.33]} rotation={[Math.PI / 2, 0, 0]}>
          <cylinderGeometry args={[0.33, 0.33, 0.25, 14]} />
          <meshStandardMaterial color="#1b1b1b" />
        </mesh>
      ))}
      {[0.55, -0.55].map((y) => (
        <mesh key={y} position={[2.11, y, 0.65]}>
          <boxGeometry args={[0.04, 0.3, 0.14]} />
          <meshBasicMaterial color="#fff6c2" />
        </mesh>
      ))}
    </group>
  );
}

function Person({ bike }: { bike: boolean }) {
  return (
    <group>
      {bike && (
        <>
          {[0.55, -0.55].map((x) => (
            <mesh key={x} position={[x, 0, 0.36]} rotation={[Math.PI / 2, 0, 0]}>
              <torusGeometry args={[0.34, 0.04, 8, 20]} />
              <meshStandardMaterial color="#222" />
            </mesh>
          ))}
          <mesh position={[0, 0, 0.62]} rotation={[0, 0, 0]}>
            <boxGeometry args={[1.0, 0.05, 0.05]} />
            <meshStandardMaterial color="#3a86ff" />
          </mesh>
        </>
      )}
      <mesh position={[bike ? -0.1 : 0, 0, bike ? 0.95 : 0.45]}>
        <cylinderGeometry args={[0.1, 0.1, bike ? 0.45 : 0.9, 8]} />
        <meshStandardMaterial color="#2b2d42" />
      </mesh>
      <mesh position={[bike ? 0 : 0, 0, bike ? 1.35 : 1.2]} rotation={[Math.PI / 2, 0, 0]}>
        <cylinderGeometry args={[0.2, 0.17, 0.6, 10]} />
        <meshStandardMaterial color={RED} />
      </mesh>
      <mesh position={[0, 0, bike ? 1.78 : 1.63]}>
        <sphereGeometry args={[0.13, 12, 10]} />
        <meshStandardMaterial color="#f1c27d" />
      </mesh>
    </group>
  );
}

function ChaseView({ c }: { c: ChaseStatus }) {
  const target = useRef<THREE.Group>(null!);
  const ring = useRef<THREE.Mesh>(null!);
  const ringMat = useRef<THREE.MeshBasicMaterial>(null!);
  const dots = useRef<(THREE.Mesh | null)[]>([]);
  const beamGeo = useRef(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]));
  const beam = useMemo(() => new THREE.Line(beamGeo.current, new THREE.LineBasicMaterial({ color: '#06d6a0', transparent: true, opacity: 0.55 })), []);
  const last = useRef({ x: NaN, y: NaN, at: 0 });
  useFrame(() => {
    const ch = sim.latest?.chase;
    if (!ch) return;
    const tg = ch.target;
    // between frames from the simulator, keep it moving at its own speed (smooth, no jumps)
    const now = performance.now();
    if (tg.x_m !== last.current.x || tg.y_m !== last.current.y) last.current = { x: tg.x_m, y: tg.y_m, at: now };
    const age = Math.min(0.3, (now - last.current.at) / 1000);
    const g = target.current;
    const px = tg.x_m + tg.speed_m_s * Math.cos(tg.heading_rad) * age;
    const py = tg.y_m + tg.speed_m_s * Math.sin(tg.heading_rad) * age;
    if (Number.isNaN(g.position.x) || Math.hypot(g.position.x - px, g.position.y - py) > 8) g.position.set(px, py, 0);
    else g.position.lerp(new THREE.Vector3(px, py, 0), 0.35);
    g.rotation.z = tg.heading_rad;
    const tr = ch.tracker;
    const has = tr.x_m !== undefined && tr.state !== 'searching';
    ring.current.visible = has;
    if (has) {
      ring.current.position.set(tr.x_m!, tr.y_m!, 0.12);
      const r = Math.max(1.2, Math.min(15, (tr.sigma_m ?? 1) * 2));
      ring.current.scale.set(r, r, 1);
      ringMat.current.color.set(STATE_COLOUR[tr.state]);
    }
    const pred = tr.pred ?? [];
    dots.current.forEach((d, k) => {
      if (!d) return;
      d.visible = has && k < pred.length;
      if (d.visible) d.position.set(pred[k][0], pred[k][1], 0.35);
    });
    const p = sim.latest!.pos_m;
    beam.visible = ch.seen;
    if (ch.seen) {
      const a = beamGeo.current.attributes.position as THREE.BufferAttribute;
      a.setXYZ(0, p[0], p[1], p[2] - 0.1);
      a.setXYZ(1, g.position.x, g.position.y, tg.size_m[2] / 2);
      a.needsUpdate = true;
    }
  });
  return (
    <group>
      <group ref={target} position={[NaN, NaN, 0]}>
        {c.kind === 'car' ? <Car /> : <Person bike={c.kind === 'bike'} />}
      </group>
      <mesh ref={ring}>
        <ringGeometry args={[0.85, 1.0, 40]} />
        <meshBasicMaterial ref={ringMat} color="#06d6a0" transparent opacity={0.85} side={THREE.DoubleSide} depthWrite={false} />
      </mesh>
      {Array.from({ length: 6 }, (_, k) => (
        <mesh key={k} ref={(m) => { dots.current[k] = m; }}>
          <sphereGeometry args={[0.22, 8, 6]} />
          <meshBasicMaterial color="#ffd166" transparent opacity={0.85 - k * 0.1} />
        </mesh>
      ))}
      <primitive object={beam} />
    </group>
  );
}

/** Draws the chase while one is on (checks twice a second; the moving parts update every frame). */
export default function ChaseLayer() {
  const s = useThrottledState(2);
  const c = s?.chase;
  return c ? <ChaseView key={c.kind} c={c} /> : null;
}
