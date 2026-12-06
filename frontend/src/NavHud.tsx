// 🧭 Navigation in the open world: a compass tape, a minimap, "find the landmark" quests and the speed buttons.
// Real pilots navigate with a heading (where the nose points, degrees clockwise from north), a bearing (the direction
// to where they want to go) and a distance. The quests teach exactly that: turn until the target is under the
// heading mark, then fly.

import { useEffect, useRef, useState } from 'react';
import DeliveryPanel from './DeliveryPanel';
import { navTarget, owArea, SURFACE_RGB } from './OpenWorld';
import { bearingDeg, dirName, DIRS, headingDeg, pad3, turnHint, wrap180 } from './navmath';
import { sim, useSimUi, useThrottledState, type Landmark } from './sim';
import { sfx } from './sounds';
import { AvoidPanel } from './Avoid';
import { ChasePanel } from './ChaseHud';
import { TrailPanel } from './TrailHud';

const FOUND_M = 25; // within this distance (horizontally) = found it
/** A short "ding" (WebAudio, no sound files): a coin. Two notes for a star. */
function ding(star: boolean): void {
  sfx(star ? 'star' : 'coin');
}

function loadFound(): string[] {
  try {
    return JSON.parse(localStorage.getItem('dronelab.ow.found') ?? '[]') as string[];
  } catch {
    return [];
  }
}

function saveFound(found: string[]): void {
  try {
    localStorage.setItem('dronelab.ow.found', JSON.stringify(found));
  } catch {
    /* private window: not remembered */
  }
}

interface Target { id: string; name: string; icon: string; x_m: number; y_m: number }
const HOME: Target = { id: 'home', name: 'Home', icon: '🏠', x_m: 0, y_m: 0 };

/** The heading tape: the nose's heading in the middle, landmarks drawn at their bearings. */
function CompassTape({ heading, x, y, marks, target }: { heading: number; x: number; y: number; marks: Target[]; target: Target | null }) {
  const W = 420, span = 70, ppd = W / (2 * span); // pixels per degree
  const ticks: React.ReactElement[] = [];
  for (let d = Math.ceil((heading - span) / 5) * 5; d <= heading + span; d += 5) {
    const px = W / 2 + (d - heading) * ppd;
    const b = ((d % 360) + 360) % 360;
    const major = b % 45 === 0;
    ticks.push(
      <div key={d} className={`tape-tick ${major ? 'major' : b % 15 === 0 ? 'mid' : ''}`} style={{ left: px }}>
        {major ? <b className={b === 0 ? 'north' : ''}>{DIRS[b / 45]}</b> : b % 15 === 0 ? <span>{pad3(b)}</span> : null}
      </div>,
    );
  }
  return (
    <div className="nav-tape" style={{ width: W }}>
      {ticks}
      {marks.map((m) => {
        const off = wrap180(bearingDeg(x, y, m.x_m, m.y_m) - heading);
        const edge = Math.abs(off) > span;
        const px = W / 2 + Math.max(-span, Math.min(span, off)) * ppd;
        const tgt = target?.id === m.id;
        return (
          <div key={m.id} className={`tape-mark ${tgt ? 'target' : ''} ${edge ? 'edge' : ''}`} style={{ left: px }}
            title={`${m.name}: bearing ${pad3(bearingDeg(x, y, m.x_m, m.y_m))}°`}>
            {edge ? (off < 0 ? `◀${m.icon}` : `${m.icon}▶`) : m.icon}
          </div>
        );
      })}
      <div className="tape-heading">{pad3(heading)}°</div>
    </div>
  );
}

/** Top-down map around the drone (north up, or turning with the drone), drawn from the loaded chunks. */
function MiniMap({ marks, target, headingUp, rangeM }: { marks: Target[]; target: Target | null; headingUp: boolean; rangeM: number }) {
  const ref = useRef<HTMLCanvasElement>(null);
  const bg = useRef<{ version: number; canvas: HTMLCanvasElement } | null>(null);
  const trail = useRef<[number, number][]>([]);
  useEffect(() => {
    const draw = () => {
      const el = ref.current, s = sim.latest, a = owArea.current;
      if (!el || !s) return;
      const g = el.getContext('2d')!;
      const S = el.width, ppm = S / (2 * rangeM);
      const [x, y] = s.pos_m;
      const last = trail.current[trail.current.length - 1];
      if (!last || Math.hypot(x - last[0], y - last[1]) > 3) trail.current = [...trail.current.slice(-400), [x, y]];
      if (a && bg.current?.version !== a.version) {
        // the surface picture: one pixel per 2 m cell, north up, houses in red
        const c = document.createElement('canvas');
        c.width = c.height = a.n;
        const cg = c.getContext('2d')!;
        const img = cg.createImageData(a.n, a.n);
        for (let j = 0; j < a.n; j++) for (let i = 0; i < a.n; i++) {
          const rgb = SURFACE_RGB[a.codes[j * a.n + i]], o = 4 * ((a.n - 1 - j) * a.n + i);
          img.data.set([rgb[0], rgb[1], rgb[2], 255], o);
        }
        cg.putImageData(img, 0, 0);
        const cell = a.cellM; // m per pixel
        cg.fillStyle = '#c0504d';
        for (const h of a.houses) cg.fillRect((h[0] - h[2] / 2 - a.x0) / cell, a.n - (h[1] + h[3] / 2 - a.y0) / cell, h[2] / cell, h[3] / cell);
        bg.current = { version: a.version, canvas: c };
      }
      const heading = headingDeg(s.euler_rad[2]);
      g.save();
      g.fillStyle = '#5c803a';
      g.fillRect(0, 0, S, S);
      g.translate(S / 2, S / 2);
      if (headingUp) g.rotate((-heading * Math.PI) / 180);
      g.scale(ppm, ppm); // now 1 unit = 1 m, +x east, +y SOUTH (canvas)
      if (a && bg.current) {
        const size = a.n * a.cellM;
        g.imageSmoothingEnabled = false;
        g.drawImage(bg.current.canvas, a.x0 - x, -(a.y0 + size - y), size, size);
      }
      // trail
      g.strokeStyle = '#4cc9f0';
      g.lineWidth = 2 / ppm;
      g.beginPath();
      trail.current.forEach(([tx, ty], i) => (i ? g.lineTo(tx - x, -(ty - y)) : g.moveTo(tx - x, -(ty - y))));
      g.stroke();
      if (sim.loopPath.length > 1) { // 🔁 the path it remembers (where it THINKS it has been)
        g.strokeStyle = '#ffd166';
        g.setLineDash([4 / ppm, 3 / ppm]);
        g.beginPath();
        sim.loopPath.forEach(([tx, ty], i) => (i ? g.lineTo(tx - x, -(ty - y)) : g.moveTo(tx - x, -(ty - y))));
        g.stroke();
        g.setLineDash([]);
      }
      g.restore();
      // landmarks (drawn upright, clamped to the edge when outside the map)
      g.font = '18px system-ui, sans-serif';
      g.textAlign = 'center';
      g.textBaseline = 'middle';
      const rot = headingUp ? (-heading * Math.PI) / 180 : 0;
      for (const m of marks) {
        let dx = (m.x_m - x) * ppm, dy = -(m.y_m - y) * ppm;
        [dx, dy] = [dx * Math.cos(rot) - dy * Math.sin(rot), dx * Math.sin(rot) + dy * Math.cos(rot)];
        const r = Math.hypot(dx, dy), lim = S / 2 - 12;
        if (r > lim) [dx, dy] = [(dx * lim) / r, (dy * lim) / r];
        if (target?.id === m.id) {
          g.strokeStyle = '#ffd166';
          g.lineWidth = 3;
          g.beginPath();
          g.arc(S / 2 + dx, S / 2 + dy, 13, 0, Math.PI * 2);
          g.stroke();
        }
        g.fillText(m.icon, S / 2 + dx, S / 2 + dy);
      }
      // 📦 no-fly zones (red) and delivery pads
      const di = sim.delivery;
      if (di && s.delivery) {
        for (const z of di.zones) {
          let zx = (z.x_m - x) * ppm, zy = -(z.y_m - y) * ppm;
          [zx, zy] = [zx * Math.cos(rot) - zy * Math.sin(rot), zx * Math.sin(rot) + zy * Math.cos(rot)];
          g.fillStyle = 'rgba(239, 71, 111, 0.35)';
          g.beginPath();
          g.arc(S / 2 + zx, S / 2 + zy, z.radius_m * ppm, 0, Math.PI * 2);
          g.fill();
        }
        const tid = s.delivery.target?.id;
        for (const p of di.places) {
          let px = (p.x_m - x) * ppm, py = -(p.y_m - y) * ppm;
          [px, py] = [px * Math.cos(rot) - py * Math.sin(rot), px * Math.sin(rot) + py * Math.cos(rot)];
          if (Math.hypot(px, py) > S / 2 - 6) continue;
          g.fillStyle = p.id === tid ? '#ffd166' : p.kind === 'depot' ? '#06d6a0' : '#4cc9f0';
          g.fillRect(S / 2 + px - 3, S / 2 + py - 3, 6, 6);
        }
      }
      // the drone: an arrow pointing where the nose points
      g.save();
      g.translate(S / 2, S / 2);
      g.rotate(headingUp ? 0 : (heading * Math.PI) / 180);
      g.fillStyle = '#ffffff';
      g.strokeStyle = '#0f1420';
      g.lineWidth = 2;
      g.beginPath();
      g.moveTo(0, -11);
      g.lineTo(7, 8);
      g.lineTo(0, 4);
      g.lineTo(-7, 8);
      g.closePath();
      g.fill();
      g.stroke();
      g.restore();
      // north marker
      const nr = headingUp ? (-heading * Math.PI) / 180 : 0;
      g.fillStyle = '#ef476f';
      g.font = 'bold 14px system-ui, sans-serif';
      g.fillText('N', S / 2 + Math.sin(nr) * (S / 2 - 10), S / 2 - Math.cos(nr) * (S / 2 - 10));
    };
    const id = window.setInterval(draw, 100);
    return () => window.clearInterval(id);
  }, [marks, target, headingUp, rangeM]);
  const click = (e: React.MouseEvent<HTMLCanvasElement>) => {
    const s = sim.latest, el = ref.current;
    if (!s || !el) return;
    const r = el.getBoundingClientRect();
    let dx = ((e.clientX - r.left) / r.width - 0.5) * el.width, dy = ((e.clientY - r.top) / r.height - 0.5) * el.height;
    if (headingUp) { // undo the map's turn
      const a = (headingDeg(s.euler_rad[2]) * Math.PI) / 180;
      [dx, dy] = [dx * Math.cos(a) - dy * Math.sin(a), dx * Math.sin(a) + dy * Math.cos(a)];
    }
    const ppm = el.width / (2 * rangeM);
    sim.send('travel', { x_m: s.pos_m[0] + dx / ppm, y_m: s.pos_m[1] - dy / ppm, label: 'the spot on the map' });
  };
  return <canvas ref={ref} width={220} height={220} className="nav-map-canvas" onClick={click}
    title="Click the map: the drone flies there by itself (up to a safe height, across, and down)." />;
}

/** 🛰 / 👁 Where the drone's position comes from: GPS, the flow camera, both, or nothing (dead reckoning). */
function NavSources() {
  const s = useThrottledState(4);
  if (!s) return null;
  const noisy = s.est_pos_m !== null; // perfect sensors = it simply knows (nothing to learn here)
  const gps = noisy && !s.gps_outage;
  const cam = s.flow?.method ?? 'off';
  const camOk = !!s.flow?.ok;
  const setGps = (on: boolean) => {
    if (!noisy) sim.send('sensors', { enabled: true, noise_scale: 1, gps_noise: true, estimator: 'ekf' });
    sim.send('gps', { outage: !on, failsafe: true });
  };
  const from = !noisy ? 'perfect sensors (it just knows)'
    : gps && camOk ? 'GPS + 👁 camera' : gps ? 'GPS' : camOk ? '👁 camera only' : '❌ nothing: it is guessing (drifting!)';
  return (
    <div className="nav-nav" title="Turn the GPS off and see if the drone can still keep its place. The downward camera (optical flow) watches the ground slide past. Try it over grass, a road from high up, and a lake.">
      <button className={`play-small ${noisy && !gps ? 'warn' : gps ? 'on' : ''}`} onClick={() => setGps(!gps)}>
        🛰 GPS {gps ? 'on' : noisy ? 'OFF' : 'on'}
      </button>
      <select value={cam} onChange={(e) => sim.send('flow', { method: e.target.value })}>
        <option value="off">👁 camera off</option>
        <option value="flow">👁 optical flow</option>
        <option value="keyframe">👁 keyframe VO</option>
      </select>
      {cam !== 'off' && (
        <button className={`play-small ${s.loop ? 'on' : ''}`} onClick={() => sim.send('loop', { on: !s.loop })}
          title="Loop closure: remember the ground every 1.5 m; when it's back somewhere it has been, recognise it and fix the drift.">
          🔁 {s.loop ? `${s.loop.closures} loops` : 'remember places'}
        </button>
      )}
      {noisy && <span>position from: <b>{from}</b></span>}{/* perfect sensors = nothing to say */}
    </div>
  );
}

/** Everything for the open world on top of the 3D view (only drawn when the open world is on). */
export default function NavHud() {
  const { openworld } = useSimUi();
  const s = useThrottledState(10);
  const [found, setFound] = useState<string[]>(loadFound);
  const [targetId, setTargetId] = useState<string | null>(null);
  const [since, setSince] = useState<number | null>(null);
  const [cheer, setCheer] = useState('');
  const [headingUp, setHeadingUp] = useState(false);
  const [rangeM, setRangeM] = useState(150);
  const landmarks: Landmark[] = openworld?.landmarks ?? [];
  const marks: Target[] = [HOME, ...landmarks];
  // next quest: the nearest landmark not found yet (then home)
  const pos = s?.pos_m ?? [0, 0, 0];
  const auto = [...landmarks].filter((l) => !found.includes(l.id))
    .sort((a, b) => Math.hypot(a.x_m - pos[0], a.y_m - pos[1]) - Math.hypot(b.x_m - pos[0], b.y_m - pos[1]))[0];
  const target: Target | null = marks.find((m) => m.id === targetId) ?? auto ?? null;
  useEffect(() => {
    if (!targetId && auto) setTargetId(auto.id); // lock the quest: it mustn't switch as the drone moves
  }, [targetId, auto]);
  const dt = s?.delivery?.target;
  const tr = s?.trail ?? null; // 🗺 the adventure trail decides the target (and what's hidden)
  const ts = tr?.step;
  const trailTarget = ts?.target && ts.kind !== 'gate' && tr?.phase !== 'debrief' && tr?.phase !== 'done' ? ts.target : null;
  const chaseTr = s?.chase?.tracker; // 🎯 the chase: point at where the TRACKER thinks it is (not where it is)
  navTarget.current = s?.chase ? (chaseTr?.x_m !== undefined && chaseTr.state !== 'searching' ? { x: chaseTr.x_m, y: chaseTr.y_m! } : null)
    : tr ? (trailTarget ? { x: trailTarget[0], y: trailTarget[1] } : null)
    : dt ? { x: dt.x_m, y: dt.y_m } : target && openworld && !s?.delivery ? { x: target.x_m, y: target.y_m } : null;
  const score = s?.coins?.score ?? 0;
  const lastScore = useRef(score);
  useEffect(() => {
    if (score > lastScore.current) ding(score - lastScore.current > 1);
    lastScore.current = score;
  }, [score]);

  useEffect(() => {
    if (!s || !target || s.on_ground || s.trail || s.chase) return; // (no landmark hunt during the trail or a chase)
    if (since === null) setSince(s.t_s);
    const d = Math.hypot(target.x_m - s.pos_m[0], target.y_m - s.pos_m[1]);
    if (d < FOUND_M && target.id !== 'home' && !found.includes(target.id)) {
      const secs = since === null ? 0 : s.t_s - since;
      const next = [...found, target.id];
      setFound(next);
      saveFound(next);
      setCheer(`⭐ You found ${target.name} in ${Math.floor(secs / 60)}:${String(Math.floor(secs % 60)).padStart(2, '0')}!`);
      setTargetId(null);
      setSince(s.t_s);
      window.setTimeout(() => setCheer(''), 6000);
    }
  }, [s, target, found, since]);

  if (!openworld || !s) return null;
  const [x, y, z] = s.pos_m;
  const heading = headingDeg(s.euler_rad[2]);
  // 🗺 trail: chapters can hide the map and the landmark labels; the tape shows the trail's target (or, on a compass
  // leg, a mark at the bearing to fly: like the heading bug on a real aircraft's compass)
  const hide = tr ? (sim.trail?.chapter.hide ?? []) : [];
  const noMap = hide.includes('minimap');
  const tapeMarks: Target[] = hide.includes('beacons') ? [] : tr ? [HOME, ...landmarks] : marks;
  let tapeTarget: Target | null = s.chase ? null : target;
  if (s.chase && chaseTr?.x_m !== undefined && chaseTr.state !== 'searching') {
    tapeTarget = { id: 'chase', name: s.chase.name, icon: s.chase.icon, x_m: chaseTr.x_m, y_m: chaseTr.y_m! };
  }
  if (tr) {
    const leg = ts?.leg;
    if (leg && !ts?.target) {
      const b = (leg.bearing_deg * Math.PI) / 180;
      tapeTarget = { id: 'leg', name: `Fly ${pad3(leg.bearing_deg)}°`, icon: '🔻', x_m: x + 1e5 * Math.sin(b), y_m: y + 1e5 * Math.cos(b) };
    } else if (trailTarget) {
      tapeTarget = { id: 'trail', name: ts!.label, icon: ts!.kind === 'balloon' ? '🎈' : ts!.kind === 'land' ? '⛺' : '🎯', x_m: trailTarget[0], y_m: trailTarget[1] };
    } else {
      tapeTarget = null;
    }
    if (tapeTarget) tapeMarks.push(tapeTarget);
  }
  const mapMarks = tr ? tapeMarks.filter((m) => m.id !== 'leg') : marks;
  const ns = y >= 0 ? `${Math.round(y)} m north` : `${Math.round(-y)} m south`;
  const ew = x >= 0 ? `${Math.round(x)} m east` : `${Math.round(-x)} m west`;
  const speed = Math.hypot(s.vel_m_s[0], s.vel_m_s[1]);
  let quest: React.ReactElement | null = null;
  if (target) {
    const d = Math.hypot(target.x_m - x, target.y_m - y);
    const b = bearingDeg(x, y, target.x_m, target.y_m);
    const turn = wrap180(b - heading);
    const how = turnHint(turn);
    quest = (
      <div className="nav-quest">
        <div className="nav-quest-title">🧭 Find {target.icon} {target.name}</div>
        <div className="nav-quest-row">
          <span className="nav-arrow" style={{ transform: `rotate(${turn}deg)` }}>⬆</span>
          <span>
            <b>{d >= 1000 ? `${(d / 1000).toFixed(2)} km` : `${Math.round(d)} m`}</b> away, bearing <b>{pad3(b)}°</b> ({dirName(b)})
            <br />
            <span className="muted">You're heading {pad3(heading)}°. {how}</span>
          </span>
        </div>
        <div className="nav-quest-row nav-travel">
          {s.travel ? (
            <>
              <span>🚁 <b>{{ climb: 'Climbing', cruise: 'Flying', descend: 'Coming down', arrived: 'Arrived' }[s.travel.phase]}</b> to {s.travel.label}
                {s.travel.phase === 'cruise' && <> · {Math.round(s.travel.remaining_m)} m · ~{Math.round(s.travel.eta_s)} s</>}
                <br /><span className="muted">at {s.travel.cruise_alt_m} m up{s.travel.tallest ? `, over ${s.travel.tallest}` : ''}{s.travel.sense ? (s.travel.sense.mode === 'sense' ? ' · 👁 eyes only' : ' · 🙈 blind') : ''}</span></span>
              <button className="play-small" onClick={() => sim.send('hover')} title="Stop here and fly it yourself">✋ I'll fly</button>
            </>
          ) : (
            <>
              <button className="play-small nav-fly-me" onClick={() => sim.send('travel', { x_m: target.x_m, y_m: target.y_m, label: target.name })}
                title="The drone flies there by itself: up to a height above everything on the way, straight across, and down. Or click the ground or the minimap.">
                🚁 Fly me there
              </button>
              <button className={`play-small ${s.travel_mode === 'sense' ? 'on' : ''}`}
                onClick={() => sim.send('travel_mode', { mode: s.travel_mode === 'sense' ? 'map' : 'sense' })}
                title={s.travel_mode === 'sense'
                  ? 'Eyes only: no map. A forward depth camera sees what is in the way; it brakes, climbs over wide things and goes round thin ones. Click for the map.'
                  : 'Map: it knows every tree and tower before it sets off. Click for eyes only (no map, a depth camera).'}>
                {s.travel_mode === 'sense' ? '👁 Eyes only' : '🗺 Map'}
              </button>
            </>
          )}
        </div>
        <div className="nav-quest-pick">
          <select value={target.id} onChange={(e) => { setTargetId(e.target.value); setSince(s.t_s); }}>
            {marks.map((m) => <option key={m.id} value={m.id}>{found.includes(m.id) ? '⭐ ' : ''}{m.icon} {m.name}</option>)}
          </select>
          <span className="muted">⭐ {found.filter((f) => landmarks.some((l) => l.id === f)).length} / {landmarks.length}</span>
          {found.length > 0 && <button className="play-small" onClick={() => { setFound([]); saveFound([]); }} title="Start the hunt again">↺</button>}
        </div>
      </div>
    );
  }
  return (
    <>
      <CompassTape heading={heading} x={x} y={y} marks={tapeMarks} target={tapeTarget} />
      {cheer && <div className="nav-cheer">{cheer}</div>}
      <div className="nav-left">
        {s.chase ? <ChasePanel s={s} /> : tr ? <TrailPanel s={s} /> : s.delivery ? <DeliveryPanel d={s.delivery} /> : quest}
        {s.travel?.sense && <AvoidPanel s={s} />}
        <div className="nav-where">
          📍 {ns}, {ew} of home · {z.toFixed(1)} m up · {speed.toFixed(1)} m/s
          {s.ground && <> · over <b>{s.ground}</b></>}
          {s.coins && <> · <b className="nav-score">🪙 {s.coins.score}</b></>}
        </div>
        <NavSources />
      </div>
      {noMap ? (
        <div className="nav-map"><div className="nav-nomap">🗺 No map in this chapter.<br />Use the compass and what you can see!</div></div>
      ) : <div className="nav-map">
        <MiniMap marks={mapMarks} target={tapeTarget} headingUp={headingUp} rangeM={rangeM} />
        <div className="nav-map-buttons">
          <button className="play-small" onClick={() => setRangeM(Math.max(50, rangeM / 2))} title="Zoom in">＋</button>
          <button className="play-small" onClick={() => setRangeM(Math.min(600, rangeM * 2))} title="Zoom out">－</button>
          <button className="play-small" onClick={() => setHeadingUp(!headingUp)}
            title="North up: the map stays still and the arrow turns. Turns with you: what's ahead is always up.">
            {headingUp ? '↻ turns with you' : '⬆ north up'}
          </button>
          <span className="muted small">{rangeM} m</span>
        </div>
      </div>}
    </>
  );
}
