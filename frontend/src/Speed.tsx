// 🐇 How fast the keys fly the drone, like a real drone's flight-mode switch (DJI Cine / Normal / Sport, ArduPilot's
// LOIT_SPEED on a switch). Above 3 m/s the backend flies in "sport mode": the controller is told the speed you want.
// Keys: 1-4 pick a speed, + / - step it (while flying, any time). Voice: "faster", "slower", "sport mode".

import { sim } from './sim';

export const SPEEDS: { m_s: number; icon: string; name: string; tip: string }[] = [
  { m_s: 1.5, icon: '🐢', name: 'Cine', tip: 'Slow and smooth, for filming and tight spaces.' },
  { m_s: 4, icon: '🚶', name: 'Normal', tip: 'Everyday flying.' },
  { m_s: 8, icon: '🚀', name: 'Fast', tip: 'Sport mode: the controller is told the speed. Needs about 8 m to stop.' },
  { m_s: 12, icon: '⚡', name: 'Sport', tip: 'Top speed (43 km/h). Needs about 18 m to stop: look ahead!' },
];

export function setSpeed(m_s: number): void {
  sim.send('cruise', { speed_m_s: m_s });
}

/** One step faster (+1) or slower (-1) than now. */
export function stepSpeed(dir: 1 | -1): void {
  const now = sim.latest?.cruise_m_s ?? SPEEDS[0].m_s;
  const i = Math.max(0, SPEEDS.findIndex((s) => s.m_s === now));
  const j = Math.min(SPEEDS.length - 1, Math.max(0, i + dir));
  if (j !== i) setSpeed(SPEEDS[j].m_s);
}

export default function SpeedPicker({ current, compact = false, disabled = false }: { current: number | undefined; compact?: boolean; disabled?: boolean }) {
  return (
    <span className="speed-picker" title="How fast W/A/S/D fly, like a real drone's mode switch. Keys 1-4, or + / - while flying. Say “faster” or “slower”.">
      {SPEEDS.map((s, i) => (
        <button key={s.m_s} className={`play-small ${current === s.m_s ? 'on' : ''}`} disabled={disabled} onClick={() => setSpeed(s.m_s)}
          title={`${i + 1}: ${s.name}, ${s.m_s} m/s (${Math.round(s.m_s * 3.6)} km/h). ${s.tip}`}>
          {s.icon}{compact ? '' : ` ${s.name}`} {s.m_s}
        </button>
      ))}
    </span>
  );
}
