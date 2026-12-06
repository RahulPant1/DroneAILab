// 🎬 The flight recorder: records the 3D view (the canvas, as a WebM video, in the browser) and, 10 times a second,
// the telemetry (height, speed, heading, battery, scene, what's happening) plus the messages as events. On stop both
// go to the backend, where ffmpeg makes an MP4, a DJI-style .SRT and a HUD video (backend/media/recordings.py).

import { useSyncExternalStore } from 'react';
import { sim } from './sim';

export const MAX_SECONDS = 300; // 5 minutes: ~150 MB at 4 Mbit/s
const MAX_WIDTH = 1280; // the video is at most this wide (a big screen's canvas can be 2880 px: huge files)

/** The 3D canvas (Scene.tsx sets it when the canvas is created). */
export const sceneCanvas: { current: HTMLCanvasElement | null } = { current: null };

interface Sample { t: number; x: number; y: number; alt: number; spd: number; hdg: number; bat: number | null; scene: string; mode: string; info: string }

type State = { phase: 'idle' | 'recording' | 'uploading'; seconds: number; message: string; lastId: string | null };
let state: State = { phase: 'idle', seconds: 0, message: '', lastId: null };
const listeners = new Set<() => void>();
const set = (patch: Partial<State>) => {
  state = { ...state, ...patch };
  listeners.forEach((fn) => fn());
};

export function useRecorder(): State {
  return useSyncExternalStore((fn) => { listeners.add(fn); return () => listeners.delete(fn); }, () => state);
}

let rec: MediaRecorder | null = null;
let chunks: Blob[] = [];
let samples: Sample[] = [];
let events: { t: number; text: string }[] = [];
let t0 = 0;
let timer = 0;
let lastLogAt = 0;
let title = '';
export const options = { sensors: true }; // 📡 paint the sensor views (flow camera, down camera, minimap) into the video

/** Picture-in-picture: whatever sensor views are on screen, small, along the right edge, each with a label. */
const SENSORS: [string, string][] = [['.flow-view canvas', 'flow camera'], ['.camera-view canvas', 'down camera'], ['.chase-cam canvas', 'tracking camera'], ['.avoid-cam canvas', 'depth camera'], ['.nav-map-canvas', 'map']];
function drawSensors(g: CanvasRenderingContext2D, W: number, H: number): void {
  const size = Math.round(H * 0.22);
  let y = Math.round(H * 0.12);
  for (const [sel, label] of SENSORS) {
    const el = document.querySelector(sel) as HTMLCanvasElement | null;
    if (!el || !el.width || el.offsetParent === null) continue;
    const k = size / Math.max(el.width, el.height);
    const w = Math.round(el.width * k), h = Math.round(el.height * k);
    const x = W - w - 12;
    g.fillStyle = 'rgba(11, 15, 24, 0.75)';
    g.fillRect(x - 4, y - 4, w + 8, h + 24);
    g.imageSmoothingEnabled = label !== 'flow camera';
    g.drawImage(el, x, y, w, h);
    g.fillStyle = '#e8ecf4';
    g.font = `${Math.max(11, Math.round(H * 0.018))}px system-ui, sans-serif`;
    g.fillText(label, x, y + h + 15);
    y += h + 34;
    if (y + size > H) break;
  }
}

/** Messages worth a big caption in the video (deliveries, crashes, stars, loops closed, arrivals...). */
const EXCITING = /^(✅|📦|💥|⭐|🔁|📍|🏆|⛔|🏠|✨|💦|🎯|🏁|🔋|🚁)/u;
let copy: HTMLCanvasElement | null = null; // the 2D canvas we actually record (a scaled copy of the 3D view)
let copyRaf = 0;

function sceneName(): string {
  if (sim.race) return sim.race.title;
  if (sim.course) return sim.course.title;
  if (sim.latest?.show && !sim.latest.show.done) return 'Light show';
  if (sim.latest?.delivery) return 'Deliveries';
  if (sim.openworld) return 'Open world';
  if (sim.terrain) return sim.terrain.title;
  return 'Free fly';
}

function infoLine(): string {
  const s = sim.latest;
  if (!s) return '';
  if (s.show && !s.show.done) return `Show: ${s.show.scene} · ${s.show.n} drones · closest ${s.show.min_sep_m?.toFixed(2) ?? '-'} m · ${s.show.collisions} collisions`;
  const parts: string[] = [];
  if (s.delivery) {
    const d = s.delivery;
    parts.push(`Score ${d.score}`);
    if (d.carrying_kg > 0 && d.target) parts.push(`carrying ${d.carrying_kg.toFixed(2)} kg → ${d.target.name}`);
    else if (d.target) parts.push(`pick up at ${d.target.name}`);
  }
  if (s.travel) parts.push(`Autopilot → ${s.travel.label}${s.travel.phase === 'cruise' ? `, ${Math.round(s.travel.remaining_m)} m` : ''}`);
  if (s.flow) parts.push(`Camera nav: ${s.flow.ok ? 'tracking' : "can't see"}`);
  if (s.coins && s.coins.score) parts.push(`Coins ${s.coins.score}`);
  if (s.race) parts.push(`Race`);
  return parts.join(' · ');
}

function sample(): void {
  const s = sim.latest;
  const t = (performance.now() - t0) / 1000;
  set({ seconds: t });
  if (t >= MAX_SECONDS) {
    stopRecording();
    return;
  }
  if (s) {
    const yaw = s.euler_rad[2];
    samples.push({
      t: Math.round(t * 100) / 100, x: s.pos_m[0], y: s.pos_m[1], alt: s.pos_m[2], spd: Math.hypot(s.vel_m_s[0], s.vel_m_s[1]),
      hdg: (((90 - (yaw * 180) / Math.PI) % 360) + 360) % 360, bat: s.battery ? s.battery.soc_pct : null,
      scene: sceneName(), mode: s.on_ground ? 'on the ground' : 'flying', info: infoLine(),
    });
  }
  for (const e of sim.log) { // new messages (delivered, collisions, found a place...) become HUD events
    if (e.at > lastLogAt) {
      lastLogAt = e.at;
      if (e.kind === 'info' && EXCITING.test(e.text)) events.push({ t: Math.round(t * 100) / 100, text: e.text });
    }
  }
}

export function startRecording(name?: string): string | null {
  const canvas = sceneCanvas.current;
  if (!canvas || typeof MediaRecorder === 'undefined') return 'Recording needs a browser that can record a canvas.';
  if (state.phase !== 'idle') return null;
  // Record a scaled 2D copy of the 3D canvas (copied 30 times a second): capturing the WebGL canvas directly gave
  // empty recordings when the scene was heavy, and its full size made huge files.
  const k = Math.min(1, MAX_WIDTH / canvas.width);
  copy = document.createElement('canvas');
  copy.width = Math.round((canvas.width * k) / 2) * 2;
  copy.height = Math.round((canvas.height * k) / 2) * 2;
  const g = copy.getContext('2d')!;
  let last = 0;
  const pump = (now: number) => {
    if (now - last >= 1000 / 31) {
      last = now;
      const src = sceneCanvas.current ?? canvas;
      g.drawImage(src, 0, 0, copy!.width, copy!.height);
      if (options.sensors) drawSensors(g, copy!.width, copy!.height);
    }
    copyRaf = requestAnimationFrame(pump);
  };
  copyRaf = requestAnimationFrame(pump);
  const stream = copy.captureStream(30);
  const type = ['video/webm;codecs=vp9', 'video/webm;codecs=vp8', 'video/webm'].find((m) => MediaRecorder.isTypeSupported(m));
  rec = new MediaRecorder(stream, { mimeType: type, videoBitsPerSecond: 4_000_000 });
  chunks = [];
  samples = [];
  events = [];
  title = name ?? sceneName();
  lastLogAt = Date.now();
  rec.ondataavailable = (e) => { if (e.data.size) chunks.push(e.data); };
  rec.onstop = () => void upload();
  t0 = performance.now();
  rec.start(1000);
  timer = window.setInterval(sample, 100);
  sample();
  set({ phase: 'recording', seconds: 0, message: '' });
  return null;
}

export function stopRecording(): void {
  if (!rec || state.phase !== 'recording') return;
  window.clearInterval(timer);
  cancelAnimationFrame(copyRaf);
  rec.stop();
  set({ phase: 'uploading', message: 'Saving the video…' });
}

async function upload(): Promise<void> {
  const blob = new Blob(chunks, { type: 'video/webm' });
  chunks = [];
  try {
    const r = await fetch(`/api/recordings?title=${encodeURIComponent(title)}&scene=${encodeURIComponent(sceneName())}`, { method: 'POST', body: blob });
    const body = await r.json();
    if (!r.ok) throw new Error(body.detail ?? `HTTP ${r.status}`);
    const p = await fetch(`/api/recordings/${body.id}/process`, {
      method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ samples, events }),
    });
    if (!p.ok) throw new Error(`HTTP ${p.status}`);
    set({ phase: 'idle', message: '🎬 Saved! Making the MP4 and the HUD video… open 🎬 Videos.', lastId: body.id });
  } catch (e) {
    set({ phase: 'idle', message: `Couldn't save the video: ${(e as Error).message}` });
  }
}
