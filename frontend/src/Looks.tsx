// 🏪 What the toy drone wears (🎮 Play only, looks only: the physics never changes): a hat, an underglow, a trail.
// Hats and the glow are drawn in the drone's body frame (x forward, y left, z up, in units of the arm length L);
// the trail is drawn in the world (ENU), from the drone's recent positions.

import { useFrame } from '@react-three/fiber';
import { useEffect, useMemo, useRef } from 'react';
import * as THREE from 'three';
import { dotTexture } from './Fx';
import { useLooks } from './looks';
import { sim } from './sim';

const UP: [number, number, number] = [Math.PI / 2, 0, 0]; // three.js cones/cylinders point along y: turn them to z (up)

/** 🎩 The hat, sitting on the drone's back (behind the yellow arrow). */
export function ToyHat({ L }: { L: number }) {
  const { hat } = useLooks();
  const spin = useRef<THREE.Group>(null);
  useFrame((_, dt) => { if (spin.current) spin.current.rotation.z += Math.min(dt, 0.05) * 14; });
  if (hat === 'hat_none') return null;
  const at: [number, number, number] = [-0.14 * L, 0, 0.1 * L];
  const dome = (color: string) => (
    <mesh rotation={UP}>
      <sphereGeometry args={[0.13 * L, 18, 10, 0, Math.PI * 2, 0, Math.PI / 2]} />
      <meshStandardMaterial color={color} />
    </mesh>
  );
  return (
    <group position={at}>
      {hat === 'hat_cap' && (
        <>
          {dome('#e63946')}
          <mesh position={[0.15 * L, 0, 0.01 * L]}>
            <boxGeometry args={[0.16 * L, 0.2 * L, 0.015 * L]} />
            <meshStandardMaterial color="#c1121f" />
          </mesh>
        </>
      )}
      {hat === 'hat_party' && (
        <>
          <mesh rotation={UP} position={[0, 0, 0.17 * L]}>
            <coneGeometry args={[0.1 * L, 0.34 * L, 16]} />
            <meshStandardMaterial color="#ff4d9d" />
          </mesh>
          <mesh position={[0, 0, 0.36 * L]}>
            <sphereGeometry args={[0.035 * L, 10, 8]} />
            <meshStandardMaterial color="#ffd166" emissive="#ffd166" emissiveIntensity={0.5} />
          </mesh>
        </>
      )}
      {hat === 'hat_propeller' && (
        <>
          {dome('#3a86ff')}
          <mesh rotation={UP} position={[0, 0, 0.16 * L]}>
            <cylinderGeometry args={[0.012 * L, 0.012 * L, 0.08 * L, 6]} />
            <meshStandardMaterial color="#222" />
          </mesh>
          <group ref={spin} position={[0, 0, 0.2 * L]}>
            {[0, Math.PI / 2].map((a) => (
              <mesh key={a} rotation={[0, 0, a]}>
                <boxGeometry args={[0.32 * L, 0.05 * L, 0.01 * L]} />
                <meshStandardMaterial color={a ? '#ffbe0b' : '#fb5607'} />
              </mesh>
            ))}
          </group>
        </>
      )}
      {hat === 'hat_wizard' && (
        <>
          <mesh rotation={UP}>
            <cylinderGeometry args={[0.2 * L, 0.2 * L, 0.012 * L, 24]} />
            <meshStandardMaterial color="#3a0ca3" />
          </mesh>
          <mesh rotation={UP} position={[0, 0, 0.25 * L]}>
            <coneGeometry args={[0.11 * L, 0.5 * L, 16]} />
            <meshStandardMaterial color="#3a0ca3" />
          </mesh>
          <mesh position={[0.09 * L, 0, 0.15 * L]}>
            <sphereGeometry args={[0.03 * L, 8, 6]} />
            <meshStandardMaterial color="#ffd166" emissive="#ffd166" emissiveIntensity={0.8} />
          </mesh>
        </>
      )}
      {hat === 'hat_crown' && (
        <>
          <mesh rotation={UP} position={[0, 0, 0.04 * L]}>
            <cylinderGeometry args={[0.12 * L, 0.11 * L, 0.08 * L, 20, 1, true]} />
            <meshStandardMaterial color="#ffc43d" metalness={0.8} roughness={0.25} side={THREE.DoubleSide} />
          </mesh>
          {[0, 1, 2, 3, 4].map((k) => {
            const a = (k / 5) * Math.PI * 2;
            return (
              <mesh key={k} rotation={UP} position={[0.115 * L * Math.cos(a), 0.115 * L * Math.sin(a), 0.11 * L]}>
                <coneGeometry args={[0.03 * L, 0.07 * L, 6]} />
                <meshStandardMaterial color="#ffc43d" metalness={0.8} roughness={0.25} />
              </mesh>
            );
          })}
          <mesh position={[0.12 * L, 0, 0.04 * L]}>
            <sphereGeometry args={[0.025 * L, 8, 6]} />
            <meshStandardMaterial color="#ef233c" emissive="#ef233c" emissiveIntensity={0.6} />
          </mesh>
        </>
      )}
    </group>
  );
}

/** 💡 A glow under the drone: neon cyan, or disco (all the colours, changing). The nav lights stay red/green. */
export function Underglow({ L }: { L: number }) {
  const { lights } = useLooks();
  const mat = useRef<THREE.MeshBasicMaterial>(null);
  const tex = useMemo(() => dotTexture(), []);
  useEffect(() => () => tex.dispose(), [tex]);
  useFrame(({ clock }) => {
    if (mat.current && lights === 'lights_disco') mat.current.color.setHSL((clock.elapsedTime * 0.6) % 1, 1, 0.55);
  });
  if (lights === 'lights_classic') return null;
  return (
    <mesh position={[0, 0, -0.12 * L]}>
      <planeGeometry args={[2.2 * L, 2.2 * L]} />
      <meshBasicMaterial ref={mat} map={tex} color={lights === 'lights_neon' ? '#00f5ff' : '#ff00aa'} transparent
        blending={THREE.AdditiveBlending} depthWrite={false} side={THREE.DoubleSide} />
    </mesh>
  );
}

const N = 120; // trail points kept
const TRAILS: Record<string, { life: number; size: number; step: number }> = {
  trail_smoke: { life: 1.8, size: 0.8, step: 0.12 },
  trail_sparkle: { life: 1.2, size: 0.35, step: 0.06 },
  trail_rainbow: { life: 1.2, size: 0.6, step: 0.05 },
};

/** 🌈 A trail behind the drone (world frame). Only drawn while it's moving and off the ground. */
export function LookTrail() {
  const { trail } = useLooks();
  const { points, pos, col, born, mat } = useMemo(() => {
    const geom = new THREE.BufferGeometry();
    const pos = new Float32Array(N * 3);
    const col = new Float32Array(N * 3);
    geom.setAttribute('position', new THREE.BufferAttribute(pos, 3).setUsage(THREE.DynamicDrawUsage));
    geom.setAttribute('color', new THREE.BufferAttribute(col, 3).setUsage(THREE.DynamicDrawUsage));
    const mat = new THREE.PointsMaterial({ size: 0.3, map: dotTexture(), vertexColors: true, transparent: true,
      blending: THREE.AdditiveBlending, depthWrite: false });
    const points = new THREE.Points(geom, mat);
    points.frustumCulled = false;
    return { points, pos, col, born: new Float32Array(N).fill(-1e9), mat };
  }, []);
  useEffect(() => () => { points.geometry.dispose(); mat.map?.dispose(); mat.dispose(); }, [points, mat]);
  const st = useRef({ next: 0, last: null as null | [number, number, number], count: 0 });

  useFrame(({ clock }) => {
    const style = TRAILS[trail];
    points.visible = !!style;
    if (!style) return;
    mat.size = style.size;
    const now = clock.elapsedTime;
    const s = sim.latest;
    if (s && !s.on_ground && s.retry_in_s == null) { // not while waiting for a retry after a crash
      const [x, y, z] = s.pos_m;
      const l = st.current.last;
      if (!l || Math.hypot(x - l[0], y - l[1], z - l[2]) >= style.step) {
        const i = st.current.next;
        st.current.next = (i + 1) % N;
        st.current.count++;
        const j = trail === 'trail_sparkle' ? 0.15 : 0;
        pos.set([x + (Math.random() - 0.5) * j, y + (Math.random() - 0.5) * j, z - 0.08 + (Math.random() - 0.5) * j], 3 * i);
        born[i] = now;
        st.current.last = [x, y, z];
      }
    }
    const c = new THREE.Color();
    for (let i = 0; i < N; i++) {
      const age = now - born[i];
      const f = age >= style.life ? 0 : 1 - age / style.life; // 1 = new, 0 = gone
      if (trail === 'trail_smoke') {
        c.setRGB(0.75, 0.75, 0.78).multiplyScalar(0.55 * f);
        if (f > 0) pos[3 * i + 2] += 0.004; // puffs drift up
      } else if (trail === 'trail_sparkle') {
        c.setHSL(0.13, 1, 0.6 + 0.3 * Math.random()).multiplyScalar(f * (Math.random() < 0.3 ? 1 : 0.4)); // twinkle
      } else {
        c.setHSL(((i / 14) % 1), 1, 0.55).multiplyScalar(f); // a rainbow along the path
      }
      col.set([c.r, c.g, c.b], 3 * i);
    }
    points.geometry.attributes.position.needsUpdate = true;
    points.geometry.attributes.color.needsUpdate = true;
  });
  return <primitive object={points} />;
}
