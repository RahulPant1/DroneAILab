// 🌦 Night, fog and rain you can see: falling rain around the camera, the drone's downward light, and the picker.
// (What they do to the SENSORS is in backend/vision/conditions.py; the sky and the fog are in World.tsx.)

import { useFrame } from '@react-three/fiber';
import { useEffect, useMemo, useRef, useState } from 'react';
import * as THREE from 'three';
import { sim, useSimUi, type Weather } from './sim';

const BOX = 40; // rain falls in a 40 m box around the camera

/** Rain: thin streaks falling (and blown a little), always around the camera. Drawn in three.js coordinates. */
export function Rain() {
  const { weather } = useSimUi();
  const n = weather.rain === 'heavy' ? 4500 : weather.rain === 'light' ? 1500 : 0;
  const geom = useMemo(() => {
    const g = new THREE.BufferGeometry();
    const pos = new Float32Array(Math.max(n, 1) * 6);
    const r = () => Math.random() * BOX - BOX / 2;
    for (let i = 0; i < n; i++) {
      const x = r(), y = Math.random() * BOX, z = r();
      pos.set([x, y, z, x + 0.05, y - 0.7, z + 0.02], i * 6);
    }
    g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    return g;
  }, [n]);
  useEffect(() => () => geom.dispose(), [geom]);
  const ref = useRef<THREE.LineSegments>(null!);
  const last = useRef(performance.now());
  useFrame(({ camera }) => {
    if (!n) return;
    const now = performance.now(), dt = Math.min(0.1, (now - last.current) / 1000);
    last.current = now;
    const a = geom.attributes.position as THREE.BufferAttribute;
    const arr = a.array as Float32Array;
    const fall = 9 * dt, cx = camera.position.x, cy = camera.position.y, cz = camera.position.z;
    for (let i = 0; i < n; i++) {
      const o = i * 6;
      let y = arr[o + 1] - fall;
      // keep every drop inside the box around the camera (wrap round)
      let x = arr[o] + 0.6 * dt;
      if (y < cy - BOX / 2 || y < 0) y += BOX;
      if (x - cx > BOX / 2) x -= BOX;
      if (x - cx < -BOX / 2) x += BOX;
      let z = arr[o + 2];
      if (z - cz > BOX / 2) z -= BOX;
      if (z - cz < -BOX / 2) z += BOX;
      if (y > cy + BOX / 2) y -= BOX;
      arr[o] = x; arr[o + 1] = y; arr[o + 2] = z;
      arr[o + 3] = x + 0.05; arr[o + 4] = y - 0.7; arr[o + 5] = z + 0.02;
    }
    a.needsUpdate = true;
  });
  if (!n) return null;
  return (
    <lineSegments ref={ref} geometry={geom} frustumCulled={false}>
      <lineBasicMaterial color="#a9c3e0" transparent opacity={weather.light === 'day' ? 0.35 : 0.5} />
    </lineSegments>
  );
}

/** 💡 The downward light under the drone (a spotlight that lights the ground below it). Drawn in ENU. */
export function DroneLight() {
  const { weather } = useSimUi();
  const light = useRef<THREE.SpotLight>(null!);
  const target = useMemo(() => new THREE.Object3D(), []);
  useFrame(() => {
    const p = sim.latest?.pos_m;
    if (!p || !light.current) return;
    light.current.position.set(p[0], p[1], p[2] - 0.08);
    target.position.set(p[0], p[1], p[2] - 10);
    target.updateMatrixWorld();
  });
  if (!weather.led) return null;
  return (
    <>
      <primitive object={target} />
      <spotLight ref={light} target={target} angle={0.7} penumbra={0.5} intensity={weather.light === 'day' ? 6 : 40}
        distance={14} decay={2} color="#fff6e0" />
    </>
  );
}

const LIGHTS: [Weather['light'], string][] = [['day', '☀️ Day'], ['dusk', '🌇 Dusk'], ['night', '🌙 Night']];
const FOGS: [number | null, string][] = [[null, 'none'], [300, 'mist (300 m)'], [60, 'fog (60 m)'], [20, 'thick (20 m)']];
const RAINS: [Weather['rain'], string][] = [['none', 'none'], ['light', 'light'], ['heavy', 'heavy']];

/** The 🌦 picker: time of day, fog, rain, and the drone's light. */
export function WeatherPicker({ compact = false }: { compact?: boolean }) {
  const { weather: w } = useSimUi();
  const [open, setOpen] = useState(false);
  const send = (patch: Partial<Weather>) => sim.send('weather', patch); // the server keeps whatever isn't in the patch
  const label = `${w.light === 'day' ? '☀️' : w.light === 'dusk' ? '🌇' : '🌙'}${w.fog_m ? '🌫' : ''}${w.rain !== 'none' ? '🌧' : ''}${w.led ? '💡' : ''}`;
  return (
    <span className="weather-picker">
      <button className="play-small" onClick={() => setOpen(!open)} title="Night, fog and rain: for your eyes AND for the drone's sensors">
        🌦 {compact ? label : `Weather ${label}`}
      </button>
      {open && (
        <div className="weather-pop">
          <div className="row">{LIGHTS.map(([k, t]) => <button key={k} className={`play-small ${w.light === k ? 'on' : ''}`} onClick={() => send({ light: k })}>{t}</button>)}</div>
          <div className="row small">🌫 Fog {FOGS.map(([k, t]) => <button key={t} className={`play-small ${w.fog_m === k ? 'on' : ''}`} onClick={() => send({ fog_m: k })}>{t}</button>)}</div>
          <div className="row small">🌧 Rain {RAINS.map(([k, t]) => <button key={k} className={`play-small ${w.rain === k ? 'on' : ''}`} onClick={() => send({ rain: k })}>{t}</button>)}</div>
          <label className="small"><input type="checkbox" checked={w.led} onChange={(e) => send({ led: e.target.checked })} /> 💡 a light under the drone (helps the camera at night, but only low down)</label>
          <div className="small muted">These change what the cameras and the lidar measure, not just the picture. Try 👁 camera navigation with the GPS off.</div>
        </div>
      )}
    </span>
  );
}
