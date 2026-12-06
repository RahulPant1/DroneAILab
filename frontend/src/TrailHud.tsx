// 🗺 The adventure trail on top of the 3D view: the panel on the left (what to do now, how far, which way), the
// chapter cards in the middle (intro, debrief with stars, the trail map), and the sounds / spoken instructions.
// The game itself runs in the simulator (backend/games/trail.py); this only shows it and sends the buttons.

import { useEffect, useRef, useState, useSyncExternalStore } from 'react';
import { bearingDeg, dirName, headingDeg, pad3, turnHint, wrap180 } from './navmath';
import { sim, useSimUi, useThrottledState, type SimState, type TrailInfo, type TrailStatus } from './sim';
import { sfx } from './sounds';
import { speak } from './Voice';

// a tiny shared switch: the 🗺 Chapters button (in the panel) opens the map (in the cards)
const ui = { mapOpen: false, v: 0, fns: new Set<() => void>() };
function setMapOpen(on: boolean) {
  ui.mapOpen = on;
  ui.v++;
  ui.fns.forEach((f) => f());
}
function useMapOpen(): boolean {
  useSyncExternalStore((f) => { ui.fns.add(f); return () => ui.fns.delete(f); }, () => ui.v);
  return ui.mapOpen;
}

const send = (action: string, extra: Record<string, unknown> = {}) => sim.send('trail', { action, ...extra });
const mmss = (s: number) => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`;

/** 🌬 Wind meter: where it comes from, how far the drone leans into it, and its speed over the ground. */
function WindRow({ s, info }: { s: SimState; info: TrailInfo }) {
  const w = info.chapter.wind;
  if (!w) return null;
  const lean = (Math.hypot(s.euler_rad[0], s.euler_rad[1]) * 180) / Math.PI;
  const gs = Math.hypot(s.vel_m_s[0], s.vel_m_s[1]);
  const heading = headingDeg(s.euler_rad[2]);
  const rel = wrap180(w.from_deg - heading); // where the wind comes from, relative to the nose
  return (
    <div className="trail-wind" title="The wind blows from where the arrow comes from. With GPS, the drone leans into it by itself to hold its line. It can only lean 25°: into a strong headwind, it slows down.">
      <span className="trail-wind-arrow" style={{ transform: `rotate(${rel + 180}deg)` }}>⬆</span>
      <span>
        🌬 <b>{w.speed_m_s} m/s</b> from the {dirName(w.from_deg)} (gusts +{w.gust_m_s})<br />
        leaning <b style={{ color: lean > 22 ? '#ef476f' : undefined }}>{lean.toFixed(0)}°</b> of 25° · over the ground <b>{gs.toFixed(1)} m/s</b>
      </span>
    </div>
  );
}

/** 📡🌫🌙 Part 2 rows: height + battery (the mast), the drone's own guess (fog, no GPS), landing tools (night). */
function SetupRows({ s, info }: { s: SimState; info: TrailInfo }) {
  const su = info.chapter.setup ?? {};
  const tr = s.trail!;
  const out: React.ReactElement[] = [];
  if (su.battery) {
    const z = s.pos_m[2];
    const b = s.battery;
    out.push(
      <div key="h" className="trail-wind" title="This drone may not fly above 50 m (real drones: 120 m by law). Climbing costs a lot of battery: watch the % while you go up, then while you fly level.">
        <span>
          ⛰ height <b style={{ color: z > 46 ? '#ef476f' : undefined }}>{z.toFixed(0)} m</b> of 50 m
          {b && <> · 🔋 <b style={{ color: b.soc_pct < 30 ? '#ef476f' : undefined }}>{b.soc_pct.toFixed(0)} %</b> ({b.power_w.toFixed(0)} W)</>}
        </span>
      </div>,
    );
  }
  if (su.gps === false) {
    const f = s.flow;
    const est = s.est_pos_m;
    const ok = !!f?.ok;
    out.push(
      <div key="g" className="trail-wind" title="No GPS in the fog: the drone guesses where it is by watching the ground slide past under its down-camera (optical flow). Distances here are from its GUESS.">
        <span>
          📵 No GPS · 👁 camera {ok ? <b>tracking ✓</b> : <b style={{ color: '#ef476f' }}>lost!</b>}
          {f && <span className="muted"> (match {f.quality.toFixed(0)})</span>}
          <br /><span className="muted">{est ? 'Distances are the drone\'s own guess.' : ''} Over water the camera gets fooled.</span>
        </span>
      </div>,
    );
  }
  if (su.precland && tr.phase === 'flying') {
    const land = tr.step?.kind === 'land' && tr.step.target ? tr.step.target : null;
    const near = land ? Math.hypot(land[0] - s.pos_m[0], land[1] - s.pos_m[1]) < 12 : false;
    out.push(
      <div key="n" className="trail-buttons">
        <button className="play-small" onClick={() => sim.send('weather', { led: !s.weather.led })}
          title="The drone's landing light: it lights up the ground just under it, so the camera can see the pad at night.">
          💡 Light {s.weather.led ? 'on' : 'off'}
        </button>
        {near && (
          <button className="play-small" disabled={s.mode === 'precland'} onClick={() => sim.send('precland', { mode: 'vision' })}
            title="The down-camera looks for the pad's marker and lands on its middle. Like real drones, it works better with the light on.">
            🎯 Precision landing
          </button>
        )}
      </div>,
    );
  }
  return <>{out}</>;
}

/** The left-hand panel while the trail is on. */
export function TrailPanel({ s }: { s: SimState }) {
  const tr = s.trail!;
  const { trail: info } = useSimUi();
  const [askHelp, setAskHelp] = useState(false);
  useEffect(() => setAskHelp(false), [tr.step_i, tr.chapter]);
  if (!info) return null;
  const ch = info.chapter;
  const st = tr.step;
  const [x, y, z] = s.est_pos_m ?? s.pos_m; // what the drone's own screen would show
  const heading = headingDeg(s.euler_rad[2]);
  let where: React.ReactElement | null = null;
  if (st?.leg && !st.target) {
    const L = st.leg;
    const turn = wrap180(L.bearing_deg - heading);
    const pct = Math.min(100, (100 * L.flown_m) / L.distance_m);
    const side = Math.abs(L.off_line_m) < 3 ? 'on the line ✓' : `${Math.abs(L.off_line_m).toFixed(0)} m ${L.off_line_m > 0 ? 'right' : 'left'} of the line`;
    where = (
      <div className="trail-leg">
        <div>🧭 Fly <b>{pad3(L.bearing_deg)}°</b> for <b>{L.distance_m} m</b></div>
        <div className="trail-bar"><div style={{ width: `${pct}%` }} /></div>
        <div className="muted">{L.flown_m.toFixed(0)} m of {L.distance_m} m · {side}</div>
        <div className="muted">You're heading {pad3(heading)}°. {turnHint(turn)}</div>
      </div>
    );
  } else if (st?.target) {
    const [tx, ty, tz] = st.target;
    const d = Math.hypot(tx - x, ty - y);
    const b = bearingDeg(x, y, tx, ty);
    const turn = wrap180(b - heading);
    const dz = tz - z;
    const height = st.kind === 'gate' || st.kind === 'balloon'
      ? (Math.abs(dz) < 1 ? ' · height ✓' : dz > 0 ? ` · ${dz.toFixed(0)} m higher (R)` : ` · ${(-dz).toFixed(0)} m lower (F)`)
      : '';
    where = (
      <div className="nav-quest-row">
        <span className="nav-arrow" style={{ transform: `rotate(${turn}deg)` }}>⬆</span>
        <span>
          <b>{Math.round(d)} m</b> away, bearing <b>{pad3(b)}°</b>{height}
          <br /><span className="muted">{turnHint(turn)}</span>
        </span>
      </div>
    );
  } else if (st) {
    where = <div className="muted">🔎 Hidden: use the clue and look around.</div>;
  }
  return (
    <div className="nav-quest trail-panel">
      <div className="nav-quest-title">{ch.icon} {tr.n}/{tr.of} · {ch.title}</div>
      <div className="trail-dots">
        {Array.from({ length: tr.steps_n }, (_, k) => (
          <span key={k} className={k < tr.step_i ? 'done' : k === tr.step_i ? 'now' : ''} />
        ))}
      </div>
      {tr.phase === 'crashed' ? (
        <div className="trail-crash">💥 Crashed! Back to {tr.checkpoint} in {Math.ceil(tr.respawn_in_s ?? 0)} s…</div>
      ) : tr.phase === 'debrief' || tr.phase === 'done' ? (
        <div className="trail-say">⭐ Chapter done!</div>
      ) : st && (
        <>
          <div className="trail-say">{st.say}</div>
          {where}
        </>
      )}
      {tr.zone && <div className="delivery-warn">⛔ You're in {tr.zone}'s no-fly zone! Get out!</div>}
      <WindRow s={s} info={info} />
      <SetupRows s={s} info={info} />
      <div className="trail-stats">
        <span title={`Aim for ${ch.par_s} s for the third star`}>⏱ {mmss(tr.time_s)} / {mmss(ch.par_s)}</span>
        <span title="Crashes send you back to the last checkpoint">💥 {tr.crashes}</span>
        {ch.zones.length > 0 && <span title="No-fly zones entered">⛔ {tr.zone_entries}</span>}
        <span title="Where a crash sends you back to">📍 {tr.checkpoint}</span>
      </div>
      <div className="trail-buttons">
        {tr.phase !== 'debrief' && tr.phase !== 'done' && (askHelp ? (
          <>
            <span className="muted">Costs this chapter's 3rd ⭐.</span>
            <button className="play-small warn" onClick={() => { send('help'); setAskHelp(false); }}>🆘 Yes, help</button>
            <button className="play-small" onClick={() => setAskHelp(false)}>No</button>
          </>
        ) : (
          <button className="play-small" onClick={() => setAskHelp(true)}
            title="The drone flies you to the next step by itself. You lose the 'on your own' star for this chapter.">
            🆘 Help
          </button>
        ))}
        <button className="play-small" onClick={() => send('retry')} title="Start this chapter again from its beginning">↺ Chapter</button>
        <button className="play-small" onClick={() => setMapOpen(true)} title="All the chapters, your stars and best times">🗺 Chapters</button>
        <button className="play-small" onClick={() => send('quit')} title="Close the trail (your stars are saved)">✕</button>
      </div>
    </div>
  );
}

function Stars({ n, big = false }: { n: number; big?: boolean }) {
  return <span className={`trail-stars ${big ? 'big' : ''}`}>{[0, 1, 2].map((k) => (k < n ? '⭐' : '☆')).join('')}</span>;
}

/** The trail map: chapters in order along the route, with your stars. Pick one to fly it. */
function TrailMap({ info, tr }: { info: TrailInfo; tr: TrailStatus }) {
  const cs = info.chapters;
  const xs = cs.map((c) => c.start[0]), ys = cs.map((c) => c.start[1]);
  const [x0, x1, y0, y1] = [Math.min(...xs), Math.max(...xs), Math.min(...ys), Math.max(...ys)];
  const W = 460, H = 190, m = 34;
  const sc = Math.min((W - 2 * m) / Math.max(1, x1 - x0), (H - 2 * m) / Math.max(1, y1 - y0));
  const px = (c: { start: [number, number] }) => [m + (c.start[0] - x0) * sc + ((W - 2 * m) - (x1 - x0) * sc) / 2,
    H - m - (c.start[1] - y0) * sc - ((H - 2 * m) - (y1 - y0) * sc) / 2];
  const pts = cs.map(px);
  return (
    <div className="trail-card">
      <h2>🗺 The Adventure Trail</h2>
      <p className="muted">From Home to Lighthouse Island: {cs.length} chapters. Finish one to unlock the next.</p>
      <svg width={W} height={H} className="trail-svg">
        <polyline points={pts.map((p) => p.join(',')).join(' ')} fill="none" stroke="#4cc9f0" strokeWidth={3} strokeDasharray="8 6" />
        {cs.map((c, k) => (
          <g key={c.id} transform={`translate(${pts[k][0]},${pts[k][1]})`} opacity={c.locked ? 0.4 : 1}
            style={{ cursor: c.locked ? 'default' : 'pointer' }} onClick={() => { if (!c.locked) { send('chapter', { chapter: c.n }); setMapOpen(false); } }}>
            <circle r={18} fill={c.n === tr.n ? '#ffd166' : '#1b2333'} stroke="#4cc9f0" strokeWidth={2} />
            <text textAnchor="middle" dominantBaseline="central" fontSize={18}>{c.locked ? '🔒' : c.icon}</text>
            <text y={30} textAnchor="middle" fontSize={11} fill="#d8dee9">{c.n}. {c.title}</text>
          </g>
        ))}
        <text x={pts[0][0]} y={pts[0][1] - 26} textAnchor="middle" fontSize={11} fill="#06d6a0">🏠 Home</text>
      </svg>
      <div className="trail-list">
        {cs.map((c) => (
          <button key={c.id} className={`play-card ${c.n === tr.n ? 'on' : ''}`} disabled={c.locked}
            onClick={() => { send('chapter', { chapter: c.n }); setMapOpen(false); }}>
            <span className="play-card-icon">{c.locked ? '🔒' : c.icon}</span>
            <span className="trail-list-text"><b>{c.n}. {c.title}</b><br /><span className="muted">{c.skill}</span></span>
            <span className="trail-list-score"><Stars n={c.stars} />{c.best_s !== null && <><br /><span className="muted">best {mmss(c.best_s)}</span></>}</span>
          </button>
        ))}
      </div>
      <div className="row"><button onClick={() => setMapOpen(false)}>Close</button></div>
    </div>
  );
}

function IntroCard({ info }: { info: TrailInfo }) {
  const ch = info.chapter;
  const chips: string[] = [];
  if (ch.ribbon) chips.push('〰 a ribbon shows the way');
  if (ch.hide.includes('minimap')) chips.push('🗺 no map');
  if (ch.hide.includes('beacons')) chips.push('🏷 no labels');
  if (ch.wind) chips.push(`🌬 wind ${ch.wind.speed_m_s} m/s from the ${dirName(ch.wind.from_deg)}`);
  if (ch.zones.length) chips.push('⛔ no-fly zones');
  const su = ch.setup ?? {};
  if (su.battery) chips.push(`🔋 a ${su.battery[0]}S ${su.battery[1]} mAh battery`, '⛰ 50 m height limit');
  if (su.gps === false) chips.push('📵 no GPS', '👁 camera navigation');
  if (su.weather?.fog_m) chips.push(`🌫 fog: you see ${su.weather.fog_m} m`);
  if (su.weather?.light === 'night') chips.push('🌙 night');
  if (su.precland) chips.push('💡 landing light', '🎯 precision landing');
  chips.push(`📏 ${ch.route_m} m`, `⏱ aim for ${mmss(ch.par_s)}`);
  return (
    <div className="trail-card intro">
      <div className="trail-kicker">Chapter {ch.n} of {info.chapters.length}</div>
      <h2>{ch.icon} {ch.title}</h2>
      <div className="trail-skill">You'll learn: <b>{ch.skill}</b></div>
      <p>{ch.story}</p>
      <p className="trail-tip">💡 {ch.tip}</p>
      <div className="trail-chips">{chips.map((c) => <span key={c}>{c}</span>)}</div>
      <div className="row">
        <button className="play-btn go" onClick={() => send('go')}>▶ Let's go!</button>
        <button className="play-small" onClick={() => setMapOpen(true)}>🗺 Chapters</button>
      </div>
    </div>
  );
}

function DebriefCard({ tr, info }: { tr: TrailStatus; info: TrailInfo }) {
  const d = tr.debrief!;
  const next = info.chapters[tr.n]; // the one after this (n is 1-based)
  return (
    <div className="trail-card debrief">
      <div className="trail-kicker">Chapter {tr.n} complete!</div>
      <h2>{d.icon} {d.title}</h2>
      <div className="trail-starrow">
        {d.stars.map((st) => (
          <div key={st.name} className={`trail-star ${st.got ? 'got' : ''}`}>
            <div className="trail-star-icon">{st.got ? '⭐' : '☆'}</div>
            <b>{st.name}</b>
            <span className="muted">{st.why}</span>
          </div>
        ))}
      </div>
      {d.new_best && <div className="trail-best">🏅 Your best on this chapter!</div>}
      <ul className="trail-facts">{d.facts.map((f) => <li key={f}>{f}</li>)}</ul>
      {d.last && <p className="trail-tip">🎉 You flew the whole trail, from Home to Lighthouse Island: steering, compass legs, clues, wind, no-fly zones, height, fog and a night landing. You're a navigator!</p>}
      <div className="row">
        {!d.last && next && <button className="play-btn go" onClick={() => send('next')}>▶ Next: {next.icon} {next.title}</button>}
        <button className="play-small" onClick={() => send('retry')}>↺ Fly it again</button>
        <button className="play-small" onClick={() => setMapOpen(true)}>🗺 Chapters</button>
        <button className="play-small" onClick={() => send('quit')}>✕ Close</button>
      </div>
    </div>
  );
}

const FLASH: Record<string, string> = { gate: '✅', pop: '🎈 Pop!', reveal: '👀 There it is!', reach: '📍', road: '🛣', land: '🛬', zone: '⛔', help: '🆘', crash: '💥', ceiling: '⛔ Height limit!', shore: '🏖 The lake!' };

/** The cards in the middle, the big flashes, the sounds and the spoken instructions. */
export default function TrailCards({ talk }: { talk: boolean }) {
  const s = useThrottledState(10);
  const { trail: info } = useSimUi();
  const mapOpen = useMapOpen();
  const tr = s?.trail ?? null;
  const lastSeq = useRef<number | null>(null);
  const lastSay = useRef('');
  const [flash, setFlash] = useState<{ text: string; kind: string; key: number } | null>(null);
  // new game events -> a sound and a short flash in the middle of the screen
  useEffect(() => {
    if (!tr) {
      lastSeq.current = null;
      return;
    }
    const seen = lastSeq.current;
    const fresh = seen === null ? [] : tr.events.filter((e) => e[0] > seen);
    if (tr.events.length) lastSeq.current = tr.events[tr.events.length - 1][0];
    else if (seen === null) lastSeq.current = 0;
    for (const [seq, kind, text] of fresh) {
      sfx(kind);
      if (FLASH[kind]) {
        const label = kind === 'gate' || kind === 'reach' || kind === 'road' || kind === 'land' ? `${FLASH[kind]} ${text}` : kind === 'zone' ? `⛔ ${text}: no-fly zone!` : kind === 'crash' ? `💥 ${text}!` : FLASH[kind];
        setFlash({ text: label, kind, key: seq });
      }
    }
  }, [tr?.events]); // eslint-disable-line react-hooks/exhaustive-deps
  useEffect(() => {
    if (!flash) return;
    const id = window.setTimeout(() => setFlash(null), 1600);
    return () => window.clearTimeout(id);
  }, [flash]);
  // say each new instruction out loud (if 🔊 talking is on)
  const say = tr?.phase === 'flying' ? tr.step?.say ?? '' : '';
  useEffect(() => {
    if (say && say !== lastSay.current) {
      lastSay.current = say;
      if (talk) speak(say);
    }
  }, [say, talk]);
  useEffect(() => {
    if (tr?.debrief && talk) {
      const n = tr.debrief.n_stars;
      speak(`Chapter done! ${n} star${n === 1 ? '' : 's'}.`);
    }
  }, [tr?.debrief?.chapter, tr?.debrief?.time_s]); // eslint-disable-line react-hooks/exhaustive-deps
  if (!tr || !info) return null;
  let card: React.ReactElement | null = null;
  if (mapOpen) card = <TrailMap info={info} tr={tr} />;
  else if (tr.phase === 'intro') card = <IntroCard info={info} />;
  else if ((tr.phase === 'debrief' || tr.phase === 'done') && tr.debrief) card = <DebriefCard tr={tr} info={info} />;
  return (
    <>
      {flash && <div key={flash.key} className={`trail-flash ${flash.kind}`}>{flash.text}</div>}
      {card && <div className="trail-overlay">{card}</div>}
    </>
  );
}
