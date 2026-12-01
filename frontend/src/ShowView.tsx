// ✨ The light show in 3D: every show drone is a small bright light with a soft glow (its LED colour), crashed ones
// fall red. Optionally the plan: a straight line from where each drone starts to its spot in the next picture
// (smart assignment = no crossings; greedy = crossings). Drawn inside Scene's ENU group.

import { useFrame, useThree } from '@react-three/fiber';
import { useMemo, useRef } from 'react';
import * as THREE from 'three';
import { sim } from './sim';

const MAX = 50;

export const showOptions = { paths: true };

export default function ShowView() {
  const core = useRef<THREE.InstancedMesh>(null!);
  const glow = useRef<THREE.InstancedMesh>(null!);
  const lines = useMemo(() => {
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(MAX * 6), 3));
    g.setDrawRange(0, 0);
    return g;
  }, []);
  const lineObj = useRef<THREE.LineSegments>(null!);
  const group = useRef<THREE.Group>(null!);
  const shownPaths = useRef<unknown>(null);
  const m = useMemo(() => new THREE.Matrix4(), []);
  const c = useMemo(() => new THREE.Color(), []);
  const camera = useThree((s) => s.camera);
  const controls = useThree((s) => s.controls) as unknown as { target: THREE.Vector3; update: () => void } | null;
  useFrame(() => {
    const sh = sim.latest?.show;
    group.current.visible = !!sh;
    if (!sh) return;
    if (sim.showViewPending && controls) { // the spectators' spot: at home, looking east at the screen
      sim.showViewPending = false;
      camera.position.set(6, 5, 0); // three.js: (east, up, -north): about 40 m from the screen
      controls.target.set(45, 18, 0);
      controls.update();
    }
    const n = Math.min(sh.pos.length, MAX);
    for (let i = 0; i < MAX; i++) {
      if (i < n) {
        const [x, y, z] = sh.pos[i];
        m.makeTranslation(x, y, z);
        const col = sh.colours[i] === '#000000' ? '#1a1f2a' : sh.colours[i];
        c.set(col);
      } else {
        m.makeScale(0, 0, 0);
      }
      core.current.setMatrixAt(i, m);
      glow.current.setMatrixAt(i, m);
      if (i < n) {
        core.current.setColorAt(i, c);
        glow.current.setColorAt(i, c);
      }
    }
    for (const mesh of [core.current, glow.current]) {
      mesh.instanceMatrix.needsUpdate = true;
      if (mesh.instanceColor) mesh.instanceColor.needsUpdate = true;
    }
    lineObj.current.visible = showOptions.paths && !sh.done;
    if (shownPaths.current !== sim.showPaths) {
      shownPaths.current = sim.showPaths;
      const a = lines.attributes.position as THREE.BufferAttribute;
      sim.showPaths.slice(0, MAX).forEach((p, i) => {
        a.setXYZ(2 * i, p[0], p[1], p[2]);
        a.setXYZ(2 * i + 1, p[3], p[4], p[5]);
      });
      a.needsUpdate = true;
      lines.setDrawRange(0, 2 * Math.min(sim.showPaths.length, MAX));
      lines.computeBoundingSphere();
    }
  });
  return (
    <group ref={group} userData={{ noShadow: true }}>
      <instancedMesh ref={core} args={[undefined, undefined, MAX]} frustumCulled={false} userData={{ noShadow: true }}>
        <sphereGeometry args={[0.35, 12, 8]} />
        <meshBasicMaterial toneMapped={false} />
      </instancedMesh>
      <instancedMesh ref={glow} args={[undefined, undefined, MAX]} frustumCulled={false} userData={{ noShadow: true }}>
        <sphereGeometry args={[1.3, 12, 8]} />
        <meshBasicMaterial transparent opacity={0.28} depthWrite={false} blending={THREE.AdditiveBlending} toneMapped={false} />
      </instancedMesh>
      <lineSegments ref={lineObj}>
        <primitive object={lines} attach="geometry" />
        <lineBasicMaterial color="#5b6b8a" transparent opacity={0.6} />
      </lineSegments>
    </group>
  );
}
