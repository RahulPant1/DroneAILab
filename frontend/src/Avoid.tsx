// 👁 Eyes-only travel (backend/autonomy/avoid.py): the forward depth camera's picture (near = bright) with what the
// drone decided, and in 3D the cubes it remembers seeing plus a line showing how far it's clear ahead.

import { useFrame } from '@react-three/fiber';
import { useEffect, useMemo, useRef } from 'react';
import * as THREE from 'three';
import { sim, useThrottledState, type SenseStatus, type SimState } from './sim';

const STATE_TEXT: Record<SenseStatus['state'], string> = {
  cruise: '✅ clear', over: '⬆ climbing over', peek: '⬆ climbing to look', round: '↪ going round', stuck: '🛑 looking round', failed: '🛑 stopped',
};

/** The depth camera (64 × 48): bright = near, dark = far or nothing within reach. */
export function AvoidPanel({ s }: { s: SimState }) {
  const se = s.travel?.sense;
  const ref = useRef<HTMLCanvasElement>(null);
  const img = useRef<ImageData | null>(null);
  useEffect(() => {
    if (!se) return;
    if (se.image) {
      const raw = atob(se.image);
      const d = new ImageData(se.w, se.h);
      for (let i = 0; i < raw.length; i++) {
        const v = raw.charCodeAt(i);
        // near = warm and bright, far = dark blue: easier to read than plain grey
        d.data[4 * i] = v;
        d.data[4 * i + 1] = Math.round(v * 0.75);
        d.data[4 * i + 2] = Math.round(90 + v * 0.2);
        d.data[4 * i + 3] = 255;
      }
      img.current = d;
    }
    const cv = ref.current;
    if (!cv || !img.current) return;
    const small = document.createElement('canvas');
    small.width = se.w;
    small.height = se.h;
    small.getContext('2d')!.putImageData(img.current, 0, 0);
    const g = cv.getContext('2d')!;
    g.imageSmoothingEnabled = false;
    g.drawImage(small, 0, 0, cv.width, cv.height);
    // the corridor it checks: the middle quarter of the picture
    g.strokeStyle = '#ffffff66';
    g.strokeRect(cv.width * 0.4, cv.height * 0.3, cv.width * 0.2, cv.height * 0.4);
  }, [se?.image, se?.w, se?.h]); // eslint-disable-line react-hooks/exhaustive-deps
  if (!se) return null;
  if (se.mode === 'blind') {
    return <div className="nav-quest avoid-panel"><b>🙈 Blind:</b> no map and no camera. It flies straight at {s.travel!.cruise_alt_m} m. Watch out!</div>;
  }
  const short = se.free_m !== null && se.free_m < 20;
  return (
    <div className="nav-quest avoid-panel">
      <div className="nav-quest-title">👁 Eyes only · {STATE_TEXT[se.state]}</div>
      <div className="avoid-cam" title="The forward depth camera: bright = near, dark = far (or nothing it can see). The box is the corridor it checks.">
        <canvas ref={ref} width={192} height={144} />
      </div>
      <div className="muted">{se.msg}</div>
      <div className="trail-stats">
        <span title="Clear distance where it's flying, from what it remembers seeing" style={{ color: short ? '#ef476f' : undefined }}>
          ↔ clear {se.free_m === null ? `> ${se.reach_m.toFixed(0)}` : se.free_m.toFixed(0)} m
        </span>
        <span title="How far the camera can see right now (fog, dusk and night cut it)">👁 sees {se.reach_m.toFixed(0)} m</span>
      </div>
    </div>
  );
}

const MAX_CUBES = 600;

function AvoidView() {
  const mesh = useRef<THREE.InstancedMesh>(null!);
  const lineGeo = useMemo(() => new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]), []);
  const lineMat = useMemo(() => new THREE.LineBasicMaterial({ color: '#06d6a0', transparent: true, opacity: 0.8 }), []);
  const line = useMemo(() => new THREE.Line(lineGeo, lineMat), [lineGeo, lineMat]);
  const last = useRef<[number, number, number][] | null>(null);
  const tmp = useMemo(() => new THREE.Object3D(), []);
  useFrame(() => {
    const se = sim.latest?.travel?.sense;
    if (!se) return;
    if (se.points && se.points !== last.current) {
      last.current = se.points;
      const n = Math.min(se.points.length, MAX_CUBES);
      for (let i = 0; i < n; i++) {
        const [x, y, z] = se.points[i];
        tmp.position.set(x, y, z);
        tmp.updateMatrix();
        mesh.current.setMatrixAt(i, tmp.matrix);
      }
      mesh.current.count = n;
      mesh.current.instanceMatrix.needsUpdate = true;
    }
    const p = sim.latest!.pos_m;
    const h = se.heading_deg;
    line.visible = h !== null && se.mode === 'sense';
    if (h !== null) {
      const L = Math.min(se.free_m ?? se.reach_m, 40);
      const a = (h * Math.PI) / 180;
      const pos = lineGeo.attributes.position as THREE.BufferAttribute;
      pos.setXYZ(0, p[0], p[1], p[2]);
      pos.setXYZ(1, p[0] + L * Math.cos(a), p[1] + L * Math.sin(a), p[2]);
      pos.needsUpdate = true;
      lineMat.color.set(se.free_m !== null && se.free_m < 20 ? '#ef476f' : '#06d6a0');
    }
  });
  return (
    <group>
      <instancedMesh ref={mesh} args={[undefined, undefined, MAX_CUBES]} frustumCulled={false}>
        <boxGeometry args={[0.95, 0.95, 0.95]} />
        <meshBasicMaterial color="#ff9f1c" transparent opacity={0.45} depthWrite={false} />
      </instancedMesh>
      <primitive object={line} />
    </group>
  );
}

/** Draws while eyes-only travel is on (checks twice a second). */
export default function AvoidLayer() {
  const s = useThrottledState(2);
  return s?.travel?.sense ? <AvoidView /> : null;
}
