// 🗺 The adventure trail in the 3D world (inside the ENU group: x east, y north, z up): the chapter's gates, balloons,
// the landing pad, the no-fly zones and (chapter 1 only) a glowing ribbon to follow. Hidden balloons appear only
// when the simulator says the drone is close enough (their position isn't sent before that).

import { useFrame } from '@react-three/fiber';
import { useEffect, useMemo, useRef } from 'react';
import * as THREE from 'three';
import Label from './Label3D';
import { sim, useSimUi, type TrailStepInfo } from './sim';

const DEG = Math.PI / 180;
const DONE = new THREE.Color('#06d6a0');
const NEXT = new THREE.Color('#ffd166');
const LATER = new THREE.Color('#d8dee9');
const BALLOON_COLOURS = ['#ef476f', '#4cc9f0', '#ff9f1c', '#b388eb'];

/** A big hoop standing up, facing its arrow, on a pole. */
function Gate({ s, n, matRef }: { s: TrailStepInfo; n: number; matRef: (m: THREE.MeshStandardMaterial | null) => void }) {
  const [x, y, z] = [s.x_m!, s.y_m!, s.z_m!];
  return (
    <group>
      <group position={[x, y, z]} rotation={[0, 0, s.heading_deg * DEG]}>
        <mesh rotation={[0, Math.PI / 2, 0]}>
          <torusGeometry args={[s.radius_m, 0.13, 12, 56]} />
          <meshStandardMaterial ref={matRef} color="#d8dee9" emissive="#222" />
        </mesh>
        <mesh rotation={[0, 0, -Math.PI / 2]}>
          <coneGeometry args={[0.35, 0.8, 16]} />
          <meshBasicMaterial color="#ffd166" transparent opacity={0.5} />
        </mesh>
        <Label text={String(n)} color="#ffd166" position={[0, 0, s.radius_m + 0.7]} size={3} />
      </group>
      <mesh position={[x, y, (z - s.radius_m) / 2]} rotation={[Math.PI / 2, 0, 0]}>
        <cylinderGeometry args={[0.06, 0.06, Math.max(0.1, z - s.radius_m), 6]} />
        <meshStandardMaterial color="#8a94a8" />
      </mesh>
    </group>
  );
}

/** A balloon on a string, bobbing. */
function Balloon({ x, y, z, colour, groupRef }: { x: number; y: number; z: number; colour: string; groupRef: (g: THREE.Group | null) => void }) {
  return (
    <group ref={groupRef} position={[x, y, z]} userData={{ base: z }}>
      <mesh scale={[0.85, 0.85, 1.05]}>
        <sphereGeometry args={[0.9, 20, 16]} />
        <meshStandardMaterial color={colour} roughness={0.35} emissive={colour} emissiveIntensity={0.25} />
      </mesh>
      <mesh position={[0, 0, -1.0]}>
        <coneGeometry args={[0.15, 0.2, 8]} />
        <meshStandardMaterial color={colour} />
      </mesh>
      <mesh position={[0, 0, -2.1]} rotation={[Math.PI / 2, 0, 0]}>
        <cylinderGeometry args={[0.015, 0.015, 2.0, 4]} />
        <meshBasicMaterial color="#e5e5e5" />
      </mesh>
    </group>
  );
}

/** A landing pad: a ring and a big H. */
function Pad({ x, y, r, label }: { x: number; y: number; r: number; label: string }) {
  return (
    <group position={[x, y, 0.04]}>
      <mesh>
        <circleGeometry args={[r, 40]} />
        <meshStandardMaterial color="#2b3a55" roughness={0.9} />
      </mesh>
      <mesh position={[0, 0, 0.01]}>
        <ringGeometry args={[r - 0.35, r, 40]} />
        <meshBasicMaterial color="#ffd166" />
      </mesh>
      {[[-0.7, 0, 0.3, 2.0], [0.7, 0, 0.3, 2.0], [0, 0, 1.4, 0.3]].map(([px, py, w, d], k) => (
        <mesh key={k} position={[px, py, 0.02]}>
          <planeGeometry args={[w, d]} />
          <meshBasicMaterial color="#ffffff" />
        </mesh>
      ))}
      <Label text={label} color="#ffd166" position={[0, 0, 2.5]} size={3} />
    </group>
  );
}

/** Chapter 1's training wheels: a glowing tube through the gates and balloons, in order. */
function Ribbon({ points }: { points: THREE.Vector3[] }) {
  const geom = useMemo(() => {
    if (points.length < 2) return null;
    const curve = new THREE.CatmullRomCurve3(points, false, 'centripetal');
    return new THREE.TubeGeometry(curve, points.length * 24, 0.07, 6, false);
  }, [points]);
  useEffect(() => () => geom?.dispose(), [geom]);
  if (!geom) return null;
  return (
    <mesh geometry={geom}>
      <meshBasicMaterial color="#4cc9f0" transparent opacity={0.55} depthWrite={false} />
    </mesh>
  );
}

export default function TrailView() {
  const { trail } = useSimUi();
  const ch = trail?.chapter;
  const mats = useRef<(THREE.MeshStandardMaterial | null)[]>([]);
  const balloons = useRef<(THREE.Group | null)[]>([]);
  const revealed = useRef<THREE.Group>(null!);
  useFrame(() => {
    const st = sim.latest?.trail;
    const i = st?.step_i ?? 0;
    const t = sim.latest?.t_s ?? 0;
    mats.current.forEach((m, k) => {
      if (!m) return;
      const c = k < i ? DONE : k === i ? NEXT : LATER;
      m.color.copy(c);
      m.emissive.copy(c).multiplyScalar(k === i ? 0.6 + 0.25 * Math.sin(t * 5) : 0.08);
    });
    balloons.current.forEach((g, k) => {
      if (!g) return;
      g.visible = k >= i; // popped = gone
      g.position.z = (g.userData.base as number) + 0.25 * Math.sin(t * 1.7 + k);
    });
    // a hidden balloon that has just shown up: its position only arrives in the live state
    const r = revealed.current;
    if (!r) return; // no chapter on screen (the trail ended): nothing is drawn, so nothing to move
    const tgt = st?.step?.target;
    const show = !!(st?.step && st.step.kind === 'balloon' && ch?.steps[i]?.hidden && tgt);
    r.visible = show;
    if (show && tgt) r.position.set(tgt[0], tgt[1], tgt[2] + 0.25 * Math.sin(t * 1.7));
  });
  const ribbon = useMemo(() => {
    if (!ch?.ribbon) return [];
    const pts = [new THREE.Vector3(ch.start[0], ch.start[1], 2)];
    for (const s of ch.steps) if (s.x_m !== null) pts.push(new THREE.Vector3(s.x_m, s.y_m!, s.z_m || 2));
    return pts;
  }, [ch]);
  if (!ch) return null;
  let gateN = 0;
  return (
    <group userData={{ noShadow: true }}>
      {ch.steps.map((s, k) => {
        if (s.kind === 'gate' && s.x_m !== null) {
          gateN += 1;
          return <Gate key={`${ch.id}${k}`} s={s} n={gateN} matRef={(m) => { mats.current[k] = m; }} />;
        }
        if (s.kind === 'balloon' && s.x_m !== null) {
          return <Balloon key={`${ch.id}${k}`} x={s.x_m} y={s.y_m!} z={s.z_m!} colour={BALLOON_COLOURS[k % 4]}
            groupRef={(g) => { balloons.current[k] = g; }} />;
        }
        if (s.kind === 'land' && s.x_m !== null) {
          return <Pad key={`${ch.id}${k}`} x={s.x_m} y={s.y_m!} r={s.radius_m} label={`⛺ ${s.label}`} />;
        }
        return null;
      })}
      <group ref={revealed} visible={false}>
        <Balloon x={0} y={0} z={0} colour="#ff006e" groupRef={() => undefined} />
        <Label text="🎈 Found it!" color="#ffd166" position={[0, 0, 1.8]} size={3} />
      </group>
      {ribbon.length > 1 && <Ribbon points={ribbon} />}
      {ch.zones.map((z) => (
        <group key={z.name + z.x_m}>
          <mesh position={[z.x_m, z.y_m, 15]} rotation={[Math.PI / 2, 0, 0]}>
            <cylinderGeometry args={[z.radius_m, z.radius_m, 30, 48, 1, true]} />
            <meshBasicMaterial color="#ef476f" transparent opacity={0.14} depthWrite={false} side={THREE.DoubleSide} />
          </mesh>
          <mesh position={[z.x_m, z.y_m, 0.06]}>
            <ringGeometry args={[z.radius_m - 0.6, z.radius_m, 64]} />
            <meshBasicMaterial color="#ef476f" transparent opacity={0.8} />
          </mesh>
          <Label text={`⛔ ${z.name}`} color="#ef476f" position={[z.x_m, z.y_m, 32]} size={8} />
        </group>
      ))}
    </group>
  );
}
