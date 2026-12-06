// 🎯 Chase: the left-hand panel (what the drone's camera sees, with the detector's box; time, % in view, distance;
// You / 🤖 Follow / 🔦 Spotlight) and the cards in the middle (a flash for each event, the debrief with stars).

import { useEffect, useRef, useState } from 'react';
import { sim, useThrottledState, type ChaseStatus, type SimState } from './sim';
import { sfx } from './sounds';
import { speak } from './Voice';

const send = (action: string, extra: Record<string, unknown> = {}) => sim.send('chase', { action, ...extra });
const mmss = (s: number) => `${Math.floor(s / 60)}:${String(Math.floor(Math.max(0, s) % 60)).padStart(2, '0')}`;
const KINDS: [ChaseStatus['kind'], string][] = [['walker', '🚶 Walker'], ['bike', '🚲 Cyclist'], ['car', '🚗 Car']];
const STATE_TEXT: Record<string, [string, string]> = {
  tracking: ['🟢 LOCKED', 'The camera sees it: each picture corrects the tracker.'],
  coasting: ['🟡 GUESSING', 'Hidden! The tracker keeps it moving at the speed it last had.'],
  lost: ['🔴 LOST', 'Too long without a sighting: the guess is no good any more. Go and look.'],
  searching: ['⚪ SEARCHING', 'Not seen yet: point the camera at the road.'],
};

/** The gimbal camera's picture (80 × 60, scaled up), the detector's box and a crosshair. */
function CameraView({ c }: { c: ChaseStatus }) {
  const ref = useRef<HTMLCanvasElement>(null);
  const img = useRef<ImageData | null>(null);
  useEffect(() => {
    if (c.image) {
      const raw = atob(c.image);
      const d = new ImageData(c.cam_w, c.cam_h);
      for (let i = 0, j = 0; i < raw.length; i += 3, j += 4) {
        d.data[j] = raw.charCodeAt(i);
        d.data[j + 1] = raw.charCodeAt(i + 1);
        d.data[j + 2] = raw.charCodeAt(i + 2);
        d.data[j + 3] = 255;
      }
      img.current = d;
    }
    const cv = ref.current;
    if (!cv || !img.current) return;
    const g = cv.getContext('2d')!;
    const small = document.createElement('canvas');
    small.width = c.cam_w;
    small.height = c.cam_h;
    small.getContext('2d')!.putImageData(img.current, 0, 0);
    g.imageSmoothingEnabled = false;
    g.drawImage(small, 0, 0, cv.width, cv.height);
    const sx = cv.width / c.cam_w;
    const sy = cv.height / c.cam_h;
    g.strokeStyle = '#ffffff88';
    g.lineWidth = 1;
    g.beginPath();
    g.moveTo(cv.width / 2 - 10, cv.height / 2);
    g.lineTo(cv.width / 2 + 10, cv.height / 2);
    g.moveTo(cv.width / 2, cv.height / 2 - 10);
    g.lineTo(cv.width / 2, cv.height / 2 + 10);
    g.stroke();
    if (c.det_box) {
      const [x0, y0, x1, y1] = c.det_box;
      g.strokeStyle = '#06d6a0';
      g.lineWidth = 2;
      g.strokeRect(x0 * sx - 3, y0 * sy - 3, (x1 - x0) * sx + 6, (y1 - y0) * sy + 6);
    }
  }, [c.image, c.det_box, c.cam_w, c.cam_h]);
  const [label, why] = STATE_TEXT[c.tracker.state];
  return (
    <div className="chase-cam" title={`The drone's camera (${c.cam_w} × ${c.cam_h} pixels). The green box = what the detector found (the target's red colour). The camera tilts by itself (gimbal ${c.gimbal_pitch_deg.toFixed(0)}°); turning left/right is the drone's job.`}>
      <canvas ref={ref} width={240} height={180} />
      <div className={`chase-lock ${c.tracker.state}`} title={why}>{label}</div>
    </div>
  );
}

export function ChasePanel({ s }: { s: SimState }) {
  const c = s.chase!;
  const left = c.round_s - c.time_s;
  const tr = c.tracker;
  const d = c.distance_m;
  const far = d > c.standoff_m * 2.5;
  return (
    <div className="nav-quest chase-panel">
      <div className="nav-quest-title">🎯 Chase {c.icon} {c.name}</div>
      {c.phase === 'intro' ? (
        <>
          <div className="trail-say">Take off (T): it sets off along the road east of home. Keep it in your camera's picture for {mmss(c.round_s)}.</div>
          <div className="trail-buttons">
            {KINDS.map(([k, label]) => (
              <button key={k} className={`play-small ${c.kind === k ? 'on' : ''}`} onClick={() => send('start', { kind: k })}>{label}</button>
            ))}
          </div>
        </>
      ) : (
        <>
          <CameraView c={c} />
          <div className="trail-stats">
            <span title="Time left">⏱ {mmss(left)}</span>
            <span title="How much of the round the camera has seen it">👁 <b>{c.in_view_pct.toFixed(0)} %</b></span>
            <span title={`The best distance is ${c.standoff_m} m behind it`} style={{ color: far ? '#ef476f' : undefined }}>
              📏 {d.toFixed(0)} m {far ? '(too far!)' : ''}
            </span>
          </div>
          {tr.vel_m_s && tr.state !== 'lost' && (
            <div className="muted" title="What the tracker has worked out from the pictures: where it is, and its speed">
              🧮 Tracker: {Math.hypot(...tr.vel_m_s).toFixed(1)} m/s · its guess is {tr.err_m?.toFixed(1)} m off
            </div>
          )}
        </>
      )}
      <div className="trail-buttons">
        {c.phase === 'on' && (c.mode === 'you' ? (
          <button className="play-small" onClick={() => send('follow')}
            title="The autopilot follows it by itself (like DJI ActiveTrack). Any flying button gives you the controls back. This round then doesn't count for stars.">
            🤖 Follow
          </button>
        ) : (
          <>
            <button className="play-small on" onClick={() => send('you')}>🕹 I'll fly</button>
            {(['ff', 'chase'] as const).map((m) => (
              <button key={m} className={`play-small ${c.method === m ? 'on' : ''}`} onClick={() => send('method', { method: m })}
                title={m === 'ff' ? 'Tracker + speed feedforward: the autopilot is told how fast it goes' : 'Plain: fly to where it was last seen (slow: the position controller is limited to 3 m/s)'}>
                {m === 'ff' ? '⚡ with speed' : '🐢 position only'}
              </button>
            ))}
          </>
        ))}
        {c.phase !== 'done' && (
          <button className={`play-small ${c.spotlight ? 'on' : ''}`} onClick={() => send('spotlight', { on: !c.spotlight })}
            title="Spotlight: the drone's nose (and camera) stays turned to the target while you fly">
            🔦 Spotlight {c.spotlight ? 'on' : 'off'}
          </button>
        )}
        <button className="play-small" onClick={() => send('retry')} title="Start again (back home, on the ground)">↺</button>
        <button className="play-small" onClick={() => send('stop')} title="End the chase">✕</button>
      </div>
      {c.kind !== 'car' && c.phase === 'on' && <div className="muted">⚠ People: stay at least 5 m away.</div>}
    </div>
  );
}

const FLASH: Record<string, [string, string]> = {
  go: ['🏁 Go!', 'chapter'], found: ['👀 Got it!', 'reveal'], lost: ['❓ Lost it!', 'zone'],
  close: ['⚠ Too close!', 'zone'], finish: ['🏁 Time!', 'finish'],
};

/** Flashes + sounds for the chase's events, and the debrief card at the end. */
export default function ChaseCards({ talk }: { talk: boolean }) {
  const s = useThrottledState(10);
  const c = s?.chase ?? null;
  const lastSeq = useRef<number | null>(null);
  const [flash, setFlash] = useState<{ text: string; key: number } | null>(null);
  useEffect(() => {
    if (!c) {
      lastSeq.current = null;
      return;
    }
    const seen = lastSeq.current;
    const fresh = seen === null ? [] : c.events.filter((e) => e[0] > seen);
    lastSeq.current = c.events.length ? c.events[c.events.length - 1][0] : (seen ?? 0);
    for (const [seq, kind] of fresh) {
      const f = FLASH[kind];
      if (!f) continue;
      sfx(f[1]);
      setFlash({ text: f[0], key: seq });
    }
  }, [c?.events]); // eslint-disable-line react-hooks/exhaustive-deps
  useEffect(() => {
    if (!flash) return;
    const id = window.setTimeout(() => setFlash(null), 1400);
    return () => window.clearTimeout(id);
  }, [flash]);
  const db = c?.debrief;
  useEffect(() => {
    if (db && talk) speak(`Time! The camera saw it ${Math.round(db.pct)} percent of the time.`);
  }, [db?.time_s]); // eslint-disable-line react-hooks/exhaustive-deps
  if (!c) return null;
  return (
    <>
      {flash && <div key={flash.key} className="trail-flash">{flash.text}</div>}
      {c.phase === 'done' && db && (
        <div className="trail-overlay">
          <div className="trail-card">
            <h2>{db.reason === 'crash' ? '💥 Crashed!' : '🏁 Time!'} {c.icon} {c.name}</h2>
            {db.counts && <div className="trail-stars big">{'⭐'.repeat(db.stars)}{'☆'.repeat(3 - db.stars)}</div>}
            <p><b>{db.pct.toFixed(0)} %</b> in view{db.new_best ? ' · 🏆 new best!' : db.best_pct !== null ? ` · best ${db.best_pct.toFixed(0)} %` : ''}</p>
            <ul className="trail-facts">{db.facts.map((f) => <li key={f}>{f}</li>)}</ul>
            <p className="muted">⭐ 50 % · ⭐⭐ 70 % · ⭐⭐⭐ 85 % of the time in the camera's picture.</p>
            <div className="trail-buttons">
              <button className="play-btn go" onClick={() => send('retry')}>↺ Again</button>
              {KINDS.filter(([k]) => k !== c.kind).map(([k, label]) => (
                <button key={k} className="play-btn" onClick={() => send('start', { kind: k })}>{label}</button>
              ))}
              <button className="play-btn" onClick={() => send('stop')}>✕ Done</button>
            </div>
          </div>
        </div>
      )}
    </>
  );
}
