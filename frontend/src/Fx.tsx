// ✨ Game "juice" for 🎮 Play: what happens in the game shows on screen and sounds right.
// The server sends effect events with their place (snapshot `fx`: coin, star, ring, crash, splash, finish, best,
// respawn); this draws each new one once: particle bursts, floating "+1", the drone's happy flip or dizzy stars,
// a short screen shake on a crash. Plus speed lines when flying fast. Looks only: nothing here touches the physics.

import { useFrame } from '@react-three/fiber';
import { useEffect, useMemo, useRef } from 'react';
import * as THREE from 'three';
import { sim, type FxEvent } from './sim';
import { sfx } from './sounds';

// ---- the drone's mood (read by Scene's toy drone) and the screen shake (read by Play) ----

export const emote: { kind: 'flip' | 'dizzy' | null; t0: number } = { kind: null, t0: 0 };
const now = () => performance.now() / 1000;
const setEmote = (kind: 'flip' | 'dizzy' | null) => { emote.kind = kind; emote.t0 = now(); };

const shakeListeners = new Set<() => void>();
export function onShake(f: () => void): () => void {
  shakeListeners.add(f);
  return () => { shakeListeners.delete(f); };
}

// ---- particles: one Points cloud for every burst ----

const MAX = 1200;
type Recipe = { n: number; colours: string[]; speed: [number, number]; up: number; gravity: number; life: number; size?: number; spread?: 'ball' | 'column' };
const RECIPES: Record<string, Recipe[]> = {
  coin: [{ n: 26, colours: ['#ffd166', '#ffe9a8', '#f4a261'], speed: [1.5, 3.5], up: 1.5, gravity: 3, life: 0.7 }],
  star: [{ n: 70, colours: ['#ffd166', '#ffffff', '#fff3b0'], speed: [2.5, 6], up: 2, gravity: 2, life: 1.1 }],
  ring: [{ n: 70, colours: ['#4cc9f0', '#ffd166', '#ef476f', '#06d6a0', '#c77dff'], speed: [2, 4.5], up: 0.5, gravity: 1, life: 0.8 }],
  crash: [
    { n: 28, colours: ['#8a94a8', '#5c6577', '#b8c0cc'], speed: [0.4, 1.2], up: 1.2, gravity: -0.3, life: 1.6, size: 2.2 },
    { n: 26, colours: ['#ff9f1c', '#ffd166', '#ef476f'], speed: [2, 5], up: 2, gravity: 6, life: 0.6 },
  ],
  splash: [{ n: 60, colours: ['#4cc9f0', '#a9def9', '#ffffff'], speed: [1.5, 3.5], up: 4, gravity: 9, life: 1.0 }],
  finish: [{ n: 160, colours: ['#ef476f', '#ffd166', '#06d6a0', '#4cc9f0', '#c77dff', '#ffffff'], speed: [2, 6], up: 5, gravity: 5, life: 2.0 }],
  best: [{ n: 260, colours: ['#ffd166', '#ffffff', '#ef476f', '#06d6a0', '#4cc9f0'], speed: [2.5, 7], up: 6, gravity: 5, life: 2.4 }],
  respawn: [{ n: 60, colours: ['#ffffff', '#4cc9f0', '#c77dff'], speed: [0.2, 0.6], up: 2.5, gravity: -0.5, life: 1.2, spread: 'column' }],
};
const POPUPS: Record<string, [string, string]> = { coin: ['+1', '#ffd166'], star: ['+10 ⭐', '#ffd166'], best: ['NEW BEST!', '#ffd166'], finish: ['FINISHED!', '#06d6a0'] };
// sounds for the events the game doesn't already play (coins ding in NavHud; the trail and the chase have their own)
const SOUNDS: Record<string, string[]> = { ring: ['gate'], crash: ['crash'], splash: ['crash'], finish: ['finish'], best: ['finish', 'star'], respawn: ['reveal'] };

export function dotTexture(): THREE.Texture {
  const c = document.createElement('canvas');
  c.width = c.height = 64;
  const g = c.getContext('2d')!;
  const grad = g.createRadialGradient(32, 32, 0, 32, 32, 32);
  grad.addColorStop(0, 'rgba(255,255,255,1)');
  grad.addColorStop(0.4, 'rgba(255,255,255,0.8)');
  grad.addColorStop(1, 'rgba(255,255,255,0)');
  g.fillStyle = grad;
  g.fillRect(0, 0, 64, 64);
  return new THREE.CanvasTexture(c);
}

function textSprite(text: string, colour: string): THREE.Sprite {
  const c = document.createElement('canvas');
  c.width = 512;
  c.height = 128;
  const g = c.getContext('2d')!;
  g.font = 'bold 84px system-ui, "Segoe UI Emoji", sans-serif';
  g.textAlign = 'center';
  g.textBaseline = 'middle';
  g.lineWidth = 12;
  g.strokeStyle = 'rgba(15,20,32,0.85)';
  g.strokeText(text, 256, 64);
  g.fillStyle = colour;
  g.fillText(text, 256, 64);
  const tex = new THREE.CanvasTexture(c);
  const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, transparent: true, depthWrite: false, depthTest: false }));
  sprite.scale.set(2.4, 0.6, 1);
  return sprite;
}

/** Bursts and popups at the places the server says (inside the ENU group: x east, y north, z up). */
export function FxLayer() {
  const { points, pos, col, vel, life, age, base, grav, popups, group } = useMemo(() => {
    const geom = new THREE.BufferGeometry();
    const pos = new Float32Array(MAX * 3);
    const col = new Float32Array(MAX * 3);
    geom.setAttribute('position', new THREE.BufferAttribute(pos, 3).setUsage(THREE.DynamicDrawUsage));
    geom.setAttribute('color', new THREE.BufferAttribute(col, 3).setUsage(THREE.DynamicDrawUsage));
    const mat = new THREE.PointsMaterial({ size: 0.22, map: dotTexture(), vertexColors: true, transparent: true,
      blending: THREE.AdditiveBlending, depthWrite: false });
    const points = new THREE.Points(geom, mat);
    points.frustumCulled = false;
    const group = new THREE.Group();
    group.add(points);
    return { points, pos, col, vel: new Float32Array(MAX * 3), life: new Float32Array(MAX), age: new Float32Array(MAX).fill(1e9),
      base: new Float32Array(MAX * 3), grav: new Float32Array(MAX), popups: [] as { s: THREE.Sprite; t: number }[], group };
  }, []);
  const seen = useRef<number | null>(null); // the newest event already drawn (null = not started: skip old ones)
  const next = useRef(0);
  useEffect(() => () => {
    points.geometry.dispose();
    (points.material as THREE.PointsMaterial).map?.dispose();
    (points.material as THREE.Material).dispose();
  }, [points]);

  const burst = (kind: string, x: number, y: number, z: number) => {
    for (const r of RECIPES[kind] ?? []) {
      for (let k = 0; k < r.n; k++) {
        const i = next.current;
        next.current = (next.current + 1) % MAX;
        const th = Math.random() * Math.PI * 2, ph = Math.acos(2 * Math.random() - 1);
        const sp = r.speed[0] + Math.random() * (r.speed[1] - r.speed[0]);
        const col3 = new THREE.Color(r.colours[k % r.colours.length]).multiplyScalar(r.size ? 0.55 : 1);
        if (r.spread === 'column') {
          pos.set([x + 0.4 * Math.cos(th), y + 0.4 * Math.sin(th), z + Math.random() * 0.4], 3 * i);
          vel.set([-sp * Math.sin(th), sp * Math.cos(th), r.up * (0.5 + Math.random())], 3 * i); // a rising spiral
        } else {
          pos.set([x, y, z], 3 * i);
          vel.set([sp * Math.sin(ph) * Math.cos(th), sp * Math.sin(ph) * Math.sin(th), sp * Math.cos(ph) + r.up * Math.random()], 3 * i);
        }
        base.set([col3.r, col3.g, col3.b], 3 * i);
        col.set([col3.r, col3.g, col3.b], 3 * i);
        grav[i] = r.gravity;
        life[i] = r.life * (0.7 + 0.6 * Math.random());
        age[i] = 0;
      }
    }
    const p = POPUPS[kind];
    if (p) {
      const s = textSprite(p[0], p[1]);
      s.position.set(x, y, z + 0.8);
      group.add(s);
      popups.push({ s, t: 0 });
    }
  };

  useFrame((_, dtRaw) => {
    const dt = Math.min(dtRaw, 0.05);
    const events: FxEvent[] = sim.latest?.fx ?? [];
    const newest = events.length ? events[events.length - 1][0] : 0;
    if (seen.current === null || newest < seen.current) seen.current = newest; // first frame or a new server: skip history
    for (const [n, kind, x, y, z, quiet] of events) {
      if (n <= seen.current) continue;
      seen.current = n;
      burst(kind, x, y, z);
      if (!quiet) (SOUNDS[kind] ?? []).forEach((k, j) => setTimeout(() => sfx(k), 180 * j));
      if (kind === 'finish' || kind === 'best') setEmote('flip');
      if (kind === 'crash' || kind === 'splash') { setEmote('dizzy'); shakeListeners.forEach((f) => f()); }
      if (kind === 'respawn' && emote.kind === 'dizzy') setEmote(null);
    }
    // move every live particle; colours fade to black = invisible with additive blending
    for (let i = 0; i < MAX; i++) {
      if (age[i] >= life[i]) {
        if (age[i] < 1e8) { col[3 * i] = col[3 * i + 1] = col[3 * i + 2] = 0; age[i] = 1e9; }
        continue;
      }
      age[i] += dt;
      vel[3 * i + 2] -= grav[i] * dt;
      for (let a = 0; a < 3; a++) {
        pos[3 * i + a] += vel[3 * i + a] * dt;
        vel[3 * i + a] *= 1 - 0.8 * dt; // air drag: bursts slow down
      }
      if (pos[3 * i + 2] < 0.02) { pos[3 * i + 2] = 0.02; vel[3 * i + 2] *= -0.3; } // bounce off the ground
      const f = Math.max(0, 1 - age[i] / life[i]);
      col[3 * i] = base[3 * i] * f;
      col[3 * i + 1] = base[3 * i + 1] * f;
      col[3 * i + 2] = base[3 * i + 2] * f;
    }
    points.geometry.attributes.position.needsUpdate = true;
    points.geometry.attributes.color.needsUpdate = true;
    for (let k = popups.length - 1; k >= 0; k--) {
      const p = popups[k];
      p.t += dt;
      p.s.position.z += 0.9 * dt;
      (p.s.material as THREE.SpriteMaterial).opacity = Math.max(0, 1 - p.t / 1.3);
      if (p.t > 1.3) {
        group.remove(p.s);
        (p.s.material as THREE.SpriteMaterial).map?.dispose();
        p.s.material.dispose();
        popups.splice(k, 1);
      }
    }
  });
  return <primitive object={group} />;
}

/** 💫 Dizzy stars circling over the drone after a crash (put inside the drone's position group). */
export function DizzyStars({ height }: { height: number }) {
  const g = useRef<THREE.Group>(null!);
  const mats = useRef<(THREE.MeshBasicMaterial | null)[]>([]);
  useFrame(() => {
    const on = emote.kind === 'dizzy' && now() - emote.t0 < 3;
    g.current.visible = on;
    if (on) g.current.rotation.z = now() * 5;
  });
  return (
    <group ref={g} position={[0, 0, height]} visible={false}>
      {[0, 1, 2].map((k) => (
        <mesh key={k} position={[0.35 * Math.cos((k * 2 * Math.PI) / 3), 0.35 * Math.sin((k * 2 * Math.PI) / 3), 0]}>
          <octahedronGeometry args={[0.07, 0]} />
          <meshBasicMaterial ref={(m) => { mats.current[k] = m; }} color="#ffd166" />
        </mesh>
      ))}
    </group>
  );
}

/** The happy flip: an extra roll (radians) for the drone model while the 'flip' emote plays (0.9 s). */
export function emoteRoll(): number {
  if (emote.kind !== 'flip') return 0;
  const t = (now() - emote.t0) / 0.9;
  if (t >= 1) { emote.kind = null; return 0; }
  const e = t < 0.5 ? 2 * t * t : 1 - (-2 * t + 2) ** 2 / 2; // ease in-out
  return e * Math.PI * 2;
}

/** 💨 Speed lines at the screen's edges when flying fast (sport mode). Updated every frame without React. */
export function SpeedLines() {
  const el = useRef<HTMLDivElement>(null);
  useEffect(() => {
    let raf = 0;
    const tick = () => {
      const v = sim.latest?.vel_m_s;
      const speed = v ? Math.hypot(v[0], v[1], v[2]) : 0;
      if (el.current) el.current.style.opacity = String(Math.min(0.55, Math.max(0, (speed - 5) / 10)));
      raf = requestAnimationFrame(tick);
    };
    raf = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(raf);
  }, []);
  return <div ref={el} className="speed-lines" />;
}
