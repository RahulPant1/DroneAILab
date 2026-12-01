// 🔁 Loop closure in 3D: the path the drone REMEMBERS (yellow, corrected each time it recognises a place) and pink
// links from where it was to the place it recognised. Drawn inside Scene's ENU group (x east, y north, z up).

import { useFrame } from '@react-three/fiber';
import { useMemo, useRef } from 'react';
import * as THREE from 'three';
import { sim } from './sim';

const MAX_PTS = 2000;
const MAX_LINKS = 12;

export default function LoopView() {
  const path = useMemo(() => {
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(MAX_PTS * 3), 3));
    g.setDrawRange(0, 0);
    return g;
  }, []);
  const links = useMemo(() => {
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(MAX_LINKS * 6), 3));
    g.setDrawRange(0, 0);
    return g;
  }, []);
  const shown = useRef<{ path: unknown; links: string }>({ path: null, links: '' });
  const group = useRef<THREE.Group>(null!);
  useFrame(() => {
    const lp = sim.latest?.loop;
    group.current.visible = !!lp;
    if (!lp) return;
    const z = Math.max(0.2, (sim.latest?.pos_m[2] ?? 2) - 1.5); // a little below the drone: visible from the chase camera
    if (shown.current.path !== sim.loopPath) {
      shown.current.path = sim.loopPath;
      const a = path.attributes.position as THREE.BufferAttribute;
      const pts = sim.loopPath.slice(-MAX_PTS);
      pts.forEach(([x, y], i) => a.setXYZ(i, x, y, z));
      a.needsUpdate = true;
      path.setDrawRange(0, pts.length);
      path.computeBoundingSphere();
    }
    const key = JSON.stringify(lp.links);
    if (shown.current.links !== key) {
      shown.current.links = key;
      const a = links.attributes.position as THREE.BufferAttribute;
      lp.links.slice(-MAX_LINKS).forEach(([x0, y0, x1, y1], i) => {
        a.setXYZ(2 * i, x0, y0, z);
        a.setXYZ(2 * i + 1, x1, y1, z);
      });
      a.needsUpdate = true;
      links.setDrawRange(0, 2 * Math.min(lp.links.length, MAX_LINKS));
      links.computeBoundingSphere();
    }
  });
  return (
    <group ref={group}>
      <line>
        <primitive object={path} attach="geometry" />
        <lineBasicMaterial color="#ffd166" transparent opacity={0.85} />
      </line>
      <lineSegments>
        <primitive object={links} attach="geometry" />
        <lineBasicMaterial color="#ff4fa3" />
      </lineSegments>
    </group>
  );
}
