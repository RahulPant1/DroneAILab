// 🎮 Game controller support (Xbox, PlayStation, most USB/Bluetooth pads) through the browser's Gamepad API.
// "Mode 2", like most real drone remotes: the LEFT stick = up/down + turn, the RIGHT stick = forward/back + sideways.
// Sticks are proportional (half a push = half speed). Buttons: A take off, B land, X stop, Y come home, LB/RB slower/faster.
// Browsers only reveal a controller after one of its buttons is pressed (privacy), so: plug it in, press any button.

import { useEffect, useState } from 'react';

export type Sticks = { forward: number; left: number; up: number; yaw: number };
export type PadAction = 'takeoff' | 'land' | 'stop' | 'home' | 'slower' | 'faster';

/** Standard-mapping button index -> what it does (and its name, for the help line). */
export const PAD_BUTTONS: [number, string, PadAction][] = [
  [0, 'A', 'takeoff'], [1, 'B', 'land'], [2, 'X', 'stop'], [3, 'Y', 'home'], [4, 'LB', 'slower'], [5, 'RB', 'faster'],
];

const DEADZONE = 0.15; // worn sticks rest a little off centre; without this the drone would creep (and take over the autopilot)

/** One axis: dead zone, then a gentle curve (fine control near the centre, full speed at the edge), in steps of 0.05. */
export function shapeAxis(v: number): number {
  const a = Math.abs(v);
  if (a < DEADZONE) return 0;
  const x = Math.min(1, (a - DEADZONE) / (1 - DEADZONE)) ** 1.5;
  return (Math.sign(v) * Math.round(x * 20)) / 20 || 0; // `|| 0` turns -0 into 0
}

/** Standard-mapping axes (0/1 = left x/y, 2/3 = right x/y; y is + DOWN) -> the same sticks the keyboard sends. */
export function padSticks(axes: readonly number[]): Sticks {
  return {
    forward: shapeAxis(-(axes[3] ?? 0)), // right stick up = forward
    left: shapeAxis(-(axes[2] ?? 0)), // right stick left = left
    up: shapeAxis(-(axes[1] ?? 0)), // left stick up = climb
    yaw: shapeAxis(-(axes[0] ?? 0)), // left stick left = turn left
  };
}

// ---- which controller is connected (for the help line) ----
let padName: string | null = null;
const listeners = new Set<() => void>();
const setPadName = (n: string | null) => { padName = n; listeners.forEach((f) => f()); };

export function useGamepad(): string | null {
  const [name, setName] = useState(padName);
  useEffect(() => {
    const f = () => setName(padName);
    listeners.add(f);
    return () => { listeners.delete(f); };
  }, []);
  return name;
}

const pads = (): Gamepad[] => (navigator.getGamepads ? [...navigator.getGamepads()].filter((p): p is Gamepad => !!p && p.connected) : []);

/** Start reading the controller: sticks go to `sendSticks` (only when they change), presses to `onAction`.
 *  Returns a function that stops it. Polls once per animation frame, and only while a controller is connected. */
export function startGamepad(sendSticks: (s: Sticks) => void, onAction: (a: PadAction) => void): () => void {
  let frame = 0;
  let last = JSON.stringify({ forward: 0, left: 0, up: 0, yaw: 0 });
  let held = new Set<number>();
  const centre = () => {
    const zero = { forward: 0, left: 0, up: 0, yaw: 0 };
    if (JSON.stringify(zero) !== last) { last = JSON.stringify(zero); sendSticks(zero); }
  };
  const poll = () => {
    frame = 0;
    const pad = pads()[0];
    if (!pad) { centre(); setPadName(null); return; }
    if (padName !== pad.id) setPadName(pad.id);
    if (document.visibilityState === 'visible') {
      const s = padSticks(pad.axes);
      const key = JSON.stringify(s);
      if (key !== last) { last = key; sendSticks(s); }
      const now = new Set(pad.buttons.flatMap((b, i) => (b.pressed ? [i] : [])));
      for (const [i, , action] of PAD_BUTTONS) if (now.has(i) && !held.has(i)) onAction(action); // on the press, not while held
      held = now;
    } else {
      centre(); // the page is hidden: never leave a stick "held"
    }
    frame = requestAnimationFrame(poll);
  };
  const start = () => { if (!frame) frame = requestAnimationFrame(poll); };
  window.addEventListener('gamepadconnected', start);
  if (pads().length) start(); // already connected (e.g. switching Play <-> Engineer)
  return () => {
    window.removeEventListener('gamepadconnected', start);
    if (frame) cancelAnimationFrame(frame);
    frame = 0;
    centre();
  };
}
