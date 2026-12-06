// 🔊 Game sounds, made on the fly with WebAudio (no sound files: the app works offline). One switch for all of them,
// remembered in localStorage. Browsers only allow sound after a click or a key press, so the audio context starts on
// the first one.

import { useEffect } from 'react';
import { sim } from './sim';

let ctx: AudioContext | null = null;
let muted = (() => {
  try { return localStorage.getItem('dronelab.sound') === '0'; } catch { return false; }
})();
const listeners = new Set<() => void>();

export function soundOn(): boolean {
  return !muted;
}

export function setSoundOn(on: boolean): void {
  muted = !on;
  try { localStorage.setItem('dronelab.sound', on ? '1' : '0'); } catch { /* private window */ }
  listeners.forEach((fn) => fn());
}

export function onSoundChange(fn: () => void): () => void {
  listeners.add(fn);
  return () => listeners.delete(fn);
}

export function audio(): AudioContext | null {
  if (muted) return null;
  try {
    ctx = ctx ?? new AudioContext();
    if (ctx.state === 'suspended') void ctx.resume();
    return ctx;
  } catch {
    return null;
  }
}

function tone(a: AudioContext, freq: number, t0: number, dur: number, type: OscillatorType = 'sine', vol = 0.08, slideTo?: number) {
  const o = a.createOscillator(), g = a.createGain();
  o.type = type;
  o.frequency.setValueAtTime(freq, t0);
  if (slideTo) o.frequency.exponentialRampToValueAtTime(slideTo, t0 + dur);
  g.gain.setValueAtTime(vol, t0);
  g.gain.exponentialRampToValueAtTime(0.0005, t0 + dur);
  o.connect(g).connect(a.destination);
  o.start(t0);
  o.stop(t0 + dur + 0.02);
}

function noise(a: AudioContext, t0: number, dur: number, from: number, to: number, vol = 0.12, type: BiquadFilterType = 'bandpass') {
  const n = Math.floor(a.sampleRate * dur);
  const buf = a.createBuffer(1, n, a.sampleRate);
  const d = buf.getChannelData(0);
  for (let i = 0; i < n; i++) d[i] = Math.random() * 2 - 1;
  const src = a.createBufferSource(), f = a.createBiquadFilter(), g = a.createGain();
  src.buffer = buf;
  f.type = type;
  f.Q.value = 1.2;
  f.frequency.setValueAtTime(from, t0);
  f.frequency.exponentialRampToValueAtTime(to, t0 + dur);
  g.gain.setValueAtTime(0.0005, t0);
  g.gain.exponentialRampToValueAtTime(vol, t0 + dur * 0.3);
  g.gain.exponentialRampToValueAtTime(0.0005, t0 + dur);
  src.connect(f).connect(g).connect(a.destination);
  src.start(t0);
  src.stop(t0 + dur);
}

export type Sfx = 'gate' | 'pop' | 'reveal' | 'reach' | 'road' | 'land' | 'crash' | 'zone' | 'help' | 'chapter' | 'finish' | 'coin' | 'star' | 'click';

/** Play one game sound. */
export function sfx(kind: Sfx | string): void {
  const a = audio();
  if (!a) return;
  const t = a.currentTime + 0.01;
  switch (kind) {
    case 'gate': // a whoosh and a chime
      noise(a, t, 0.35, 400, 3000, 0.18);
      tone(a, 1318, t + 0.12, 0.25, 'triangle', 0.07);
      break;
    case 'pop':
      noise(a, t, 0.08, 2500, 600, 0.35, 'lowpass');
      tone(a, 880, t, 0.12, 'square', 0.04, 220);
      break;
    case 'reveal': // sparkle going up
      [1047, 1319, 1568, 2093].forEach((f, i) => tone(a, f, t + i * 0.06, 0.18, 'sine', 0.06));
      break;
    case 'reach':
    case 'road':
    case 'shore':
    case 'land':
      [784, 988, 1175].forEach((f, i) => tone(a, f, t + i * 0.09, 0.22, 'triangle', 0.08));
      break;
    case 'crash':
      tone(a, 160, t, 0.5, 'sawtooth', 0.12, 40);
      noise(a, t, 0.45, 900, 120, 0.3, 'lowpass');
      break;
    case 'ceiling':
    case 'zone': // a buzzer
      tone(a, 220, t, 0.18, 'square', 0.06);
      tone(a, 220, t + 0.24, 0.18, 'square', 0.06);
      break;
    case 'help':
      tone(a, 660, t, 0.15, 'sine', 0.07);
      tone(a, 880, t + 0.16, 0.2, 'sine', 0.07);
      break;
    case 'chapter': // a little horn call
      [523, 659, 784].forEach((f, i) => tone(a, f, t + i * 0.12, 0.3, 'triangle', 0.08));
      break;
    case 'finish': // fanfare
      [523, 659, 784, 1047, 784, 1047].forEach((f, i) => tone(a, f, t + i * 0.11, i === 5 ? 0.6 : 0.18, 'triangle', 0.09));
      break;
    case 'coin':
      [1319, 1760].forEach((f, i) => tone(a, f, t + i * 0.07, 0.15, 'square', 0.05));
      break;
    case 'star':
      [988, 1319, 1568].forEach((f, i) => tone(a, f, t + i * 0.07, 0.15, 'square', 0.05));
      break;
    default:
      tone(a, 1200, t, 0.05, 'sine', 0.04);
  }
}

/** 🚁 The motors' hum: its pitch and loudness follow the motors (only while they spin). Quiet on purpose. */
export function useMotorHum(enabled: boolean): void {
  useEffect(() => {
    if (!enabled) return;
    let nodes: { o1: OscillatorNode; o2: OscillatorNode; g: GainNode; f: BiquadFilterNode } | null = null;
    const start = (a: AudioContext) => {
      const o1 = a.createOscillator(), o2 = a.createOscillator(), g = a.createGain(), f = a.createBiquadFilter();
      o1.type = 'sawtooth';
      o2.type = 'sawtooth';
      f.type = 'lowpass';
      f.frequency.value = 700;
      g.gain.value = 0;
      o1.connect(f);
      o2.connect(f);
      f.connect(g).connect(a.destination);
      o1.start();
      o2.start();
      nodes = { o1, o2, g, f };
    };
    const id = window.setInterval(() => {
      const a = ctx; // only once a click has started the audio (never start it from a timer)
      if (!a || muted) {
        if (nodes) nodes.g.gain.value = 0;
        return;
      }
      if (!nodes) start(a);
      const s = sim.latest, n = nodes!;
      const spin = s && s.armed && !s.paused ? s.motor_pct.reduce((x, y) => x + y, 0) / 4 / 100 : 0;
      const t = a.currentTime;
      const f = 70 + 110 * spin;
      n.o1.frequency.setTargetAtTime(f, t, 0.08);
      n.o2.frequency.setTargetAtTime(f * 1.51, t, 0.08); // a fifth up: sounds like more than one propeller
      n.f.frequency.setTargetAtTime(400 + 900 * spin, t, 0.1);
      n.g.gain.setTargetAtTime(spin > 0.02 ? 0.018 + 0.03 * spin : 0, t, 0.15);
    }, 100);
    const wake = () => audio(); // the first click / key press starts the audio context
    window.addEventListener('pointerdown', wake);
    window.addEventListener('keydown', wake);
    return () => {
      window.clearInterval(id);
      window.removeEventListener('pointerdown', wake);
      window.removeEventListener('keydown', wake);
      if (nodes) {
        nodes.o1.stop();
        nodes.o2.stop();
        nodes.g.disconnect();
      }
    };
  }, [enabled]);
}
