// Flight buttons, keyboard nudges, a "fly to" box, and the mission bar (course + autopilot).

import { startGamepad, useGamepad } from './gamepad';
import SpeedPicker, { SPEEDS, setSpeed, stepSpeed } from './Speed';
import { WeatherPicker } from './Weather';
import { useEffect, useRef, useState } from 'react';
import FieldMap from './FieldMap';
import MissionPlanner from './MissionPlanner';
import { api, compassName, sim, useSimUi, useThrottledState, type EkfHealth, type GotoMode, type SimState } from './sim';
import SitlBar from './SitlPanel';
import VoiceBar, { speak } from './Voice';

// Held keys move the drone. Uses e.code (the physical key), so it works on any keyboard layout
// and with Shift held. Arrow keys = same as W/A/S/D; Space/Shift = up/down (like flying in games).
const MOVE_KEYS: Record<string, [keyof Sticks, number]> = {
  KeyW: ['forward', 1], KeyS: ['forward', -1], ArrowUp: ['forward', 1], ArrowDown: ['forward', -1],
  KeyA: ['left', 1], KeyD: ['left', -1], ArrowLeft: ['left', 1], ArrowRight: ['left', -1],
  KeyR: ['up', 1], KeyF: ['up', -1], Space: ['up', 1], ShiftLeft: ['up', -1], ShiftRight: ['up', -1],
  KeyQ: ['yaw', 1], KeyE: ['yaw', -1],
};
type Sticks = { forward: number; left: number; up: number; yaw: number };

/** One-press shortcuts: T take off, L land, H hover, P pause/resume, 1-4 / + / - flying speed,
 *  Enter = race again (only in a race). */
function pressShortcut(code: string, takeoffAltM: number): boolean {
  const s = sim.latest;
  if (!s) return false;
  const flying = s.mode === 'takeoff' || s.mode === 'hover' || s.mode === 'mission';
  const settling = (s.gps_settle_left_s ?? 0) > 0 && s.mode === 'idle';
  switch (code) {
    case 'KeyT':
      if (!flying && s.mode !== 'land' && !settling) sim.send('takeoff', { alt_m: takeoffAltM });
      return true;
    case 'KeyL':
      if (flying) sim.send('land');
      return true;
    case 'KeyH':
      if (flying) sim.send('hover');
      return true;
    case 'KeyP':
      sim.send(s.paused ? 'resume' : 'pause');
      return true;
    case 'Digit1': case 'Digit2': case 'Digit3': case 'Digit4':
      setSpeed(SPEEDS[Number(code.slice(5)) - 1].m_s); // 🐇 like a real drone's mode switch
      return true;
    case 'Equal': case 'NumpadAdd':
      stepSpeed(1);
      return true;
    case 'Minus': case 'NumpadSubtract':
      stepSpeed(-1);
      return true;
    case 'Enter':
    case 'NumpadEnter':
      if (!s.race) return false;
      sim.send('reset');
      return true;
  }
  return false;
}

function isTyping(target: EventTarget | null): boolean {
  const el = target as HTMLElement | null;
  return !!el && (el.tagName === 'INPUT' || el.tagName === 'SELECT' || el.tagName === 'TEXTAREA');
}

/** Hold the move keys to move the target. Sends only when the set of held keys changes. */
export function useKeyboardSticks(takeoffAltM: number): void {
  const altRef = useRef(takeoffAltM);
  altRef.current = takeoffAltM;
  useEffect(() => {
    const held = new Set<string>();
    let last = '';
    const send = () => {
      const s: Sticks = { forward: 0, left: 0, up: 0, yaw: 0 };
      held.forEach((k) => {
        const [axis, sign] = MOVE_KEYS[k];
        s[axis] = Math.max(-1, Math.min(1, s[axis] + sign)); // W + Up arrow together is still full stick
      });
      const key = JSON.stringify(s);
      if (key !== last) {
        last = key;
        sim.send('sticks', s);
      }
    };
    const down = (e: KeyboardEvent) => {
      if (isTyping(e.target) || e.ctrlKey || e.metaKey || e.altKey) return;
      if (e.code in MOVE_KEYS) {
        e.preventDefault(); // no page scrolling (arrows/Space) and no "clicking" a focused button with Space
        held.add(e.code);
        send();
      } else if (!e.repeat && pressShortcut(e.code, altRef.current)) {
        e.preventDefault();
      }
    };
    const up = (e: KeyboardEvent) => {
      if (e.code in MOVE_KEYS && !isTyping(e.target)) e.preventDefault(); // Space would click a focused button on release
      held.delete(e.code);
      send();
    };
    const release = () => {
      held.clear();
      send();
    };
    window.addEventListener('keydown', down);
    window.addEventListener('keyup', up);
    window.addEventListener('blur', release);
    // 🎮 a game controller flies with the same sticks; its buttons do the same as T / L and the Stop / Home buttons
    const stopPad = startGamepad((st) => sim.send('sticks', st), (a) => {
      if (a === 'takeoff') pressShortcut('KeyT', altRef.current);
      else if (a === 'land') pressShortcut('KeyL', altRef.current);
      else if (a === 'stop') sim.send('voice', { text: 'stop' });
      else if (a === 'home') sim.send('voice', { text: 'come home' });
      else stepSpeed(a === 'faster' ? 1 : -1);
    });
    return () => {
      stopPad();
      window.removeEventListener('keydown', down);
      window.removeEventListener('keyup', up);
      window.removeEventListener('blur', release);
    };
  }, []);
}

export default function Controls({ follow, setFollow, onLearn, onOpenLog }: { follow: boolean; setFollow: (v: boolean) => void; onLearn: (slug: string) => void; onOpenLog: (id: string) => void }) {
  const [alt, setAlt] = useState(2);
  useKeyboardSticks(alt);
  const pad = useGamepad();
  const { status } = useSimUi();
  const s = useThrottledState(5);
  const [target, setTarget] = useState({ x: 3, y: 0, alt: 2 });
  const auto = s?.mode === 'mission' || s?.mode === 'precland'; // an autopilot is flying; Hover / Land / Go take over
  const flying = s?.mode === 'takeoff' || s?.mode === 'hover' || auto;
  const offline = status !== 'open';
  const settling = (s?.gps_settle_left_s ?? 0) > 0 && s?.mode === 'idle';

  return (
    <div className="controls">
      <VoiceBar onLearn={onLearn} />
      <div className="row">
        <button className="primary big" disabled={offline || flying || s?.mode === 'land' || settling}
          onClick={() => sim.send('takeoff', { alt_m: alt })}
          title={settling ? 'Pre-arm check: the drone is averaging GPS fixes so it knows where it is before flying' : undefined}>
          {settling ? (s!.gps_outage ? '📵 No GPS fix' : `🛰 GPS settling ${s!.gps_settle_left_s.toFixed(1)} s`) : '🛫 Take off'}
        </button>
        <label className="inline" title="Take-off altitude">
          to <input type="number" min={0.3} max={50} step={0.5} value={alt} onChange={(e) => setAlt(Number(e.target.value))} /> m
        </label>
        <button disabled={offline || !flying} onClick={() => sim.send('hover')} title="Stop and hold the current position">⏸ Hover here</button>
        <button disabled={offline || !(flying || s?.mode === 'land')} onClick={() => sim.send('land')}>🛬 Land</button>
        <span className="spacer" />
        <label className="inline">🐇 <SpeedPicker current={s?.cruise_m_s} compact disabled={offline} /></label>
        <WeatherPicker />
        <label className="inline" title="Run the simulation faster than real time (handy for long surveys)">
          ⏩
          <select value={s?.time_scale ?? 1} disabled={offline} onChange={(e) => sim.send('speed', { factor: Number(e.target.value) })}>
            {[1, 2, 4, 8].map((f) => <option key={f} value={f}>{f === 1 ? 'real time' : `${f}× faster`}</option>)}
          </select>
        </label>
        <button disabled={offline} onClick={() => sim.send(s?.paused ? 'resume' : 'pause')}>{s?.paused ? '▶ Resume' : '⏯ Pause'}</button>
        <button disabled={offline} onClick={() => sim.send('reset')} title="Put the drone back on the ground at the start">↺ Reset</button>
      </div>
      <div className="row small">
        {s?.failsafe ? (
          <span className="keys gps-lost" title="GPS-loss failsafe: no position hold. The keys tilt the drone directly; it keeps coasting until you tilt the other way.">
            Failsafe: <kbd>W</kbd><kbd>S</kbd><kbd>A</kbd><kbd>D</kbd> <b>tilt</b> the drone {s.failsafe_tilt_deg.toFixed(0)}°
            {s.failsafe_drag_n_s_m > 0
              ? ' (it coasts, slowed by the extra failsafe drag: counter-steer to stop sooner)'
              : ' (real physics: it coasts until you tilt the other way)'}
            {' '}(or arrows) · <kbd>R</kbd><kbd>F</kbd> / <kbd>Space</kbd><kbd>Shift</kbd> up/down · <kbd>Q</kbd><kbd>E</kbd> turn
          </span>
        ) : (
          <span className="keys">
            <kbd>W</kbd><kbd>S</kbd> or <kbd>↑</kbd><kbd>↓</kbd> forward/back · <kbd>A</kbd><kbd>D</kbd> or <kbd>←</kbd><kbd>→</kbd> left/right
            {' '}· <kbd>Space</kbd><kbd>Shift</kbd> or <kbd>R</kbd><kbd>F</kbd> up/down · <kbd>Q</kbd><kbd>E</kbd> turn
            <span title="One-press shortcuts: T take off, L land, H hover here, P pause/resume, Enter race again (in a race)"> · <kbd>T</kbd> take off · <kbd>L</kbd> land · <kbd>H</kbd> hover · <kbd>P</kbd> pause{s?.race ? <> · <kbd>Enter</kbd> race again</> : null}</span>
            {pad && <span title={pad}> · 🎮 left stick up/down + turn, right stick move, A take off, B land, X stop, Y home, LB/RB speed</span>}
          </span>
        )}
        <span className="spacer" />
        <label className="inline" title="Fly to a point (metres east, north, up)">
          Fly to x <input type="number" step={0.5} value={target.x} onChange={(e) => setTarget({ ...target, x: Number(e.target.value) })} />
          y <input type="number" step={0.5} value={target.y} onChange={(e) => setTarget({ ...target, y: Number(e.target.value) })} />
          alt <input type="number" step={0.5} min={0.3} value={target.alt} onChange={(e) => setTarget({ ...target, alt: Number(e.target.value) })} />
          <button disabled={offline || !flying} onClick={() => sim.send('target', { x_m: target.x, y_m: target.y, alt_m: target.alt })}>Go</button>
        </label>
        <label className="inline"><input type="checkbox" checked={follow} onChange={(e) => setFollow(e.target.checked)} /> camera follows</label>
      </div>
      <RaceBar s={s} offline={offline} onLearn={onLearn} />
      <MissionBar s={s} offline={offline} onLearn={onLearn} />
      <ExploreBar s={s} offline={offline} onLearn={onLearn} />
      <FormationBar status={status} onLearn={onLearn} />
      <WindBar status={status} onLearn={onLearn} />
      <SensorBar s={s} status={status} onLearn={onLearn} />
      <BatteryBar s={s} offline={offline} onLearn={onLearn} />
      <SitlBar a={s?.sitl} offline={offline} onLearn={onLearn} onOpenLog={onOpenLog} />
    </div>
  );
}

/** Rings race: pick a track, then fly through the hoops in order as fast as you can. */
function RaceBar({ s, offline, onLearn }: { s: SimState | null; offline: boolean; onLearn: (slug: string) => void }) {
  const { race } = useSimUi();
  const [tracks, setTracks] = useState<Record<string, { title: string; best_s: number | null }>>({});
  const finished = s?.race?.finished ?? false;
  useEffect(() => {
    // Refresh the list (with best times) at start and whenever a race finishes.
    api.raceTracks().then((r) => setTracks(r.tracks)).catch(() => setTracks({}));
  }, [finished]);

  return (
    <div className="row small race-bar">
      <label className="inline" title="A game: fly through the hoops in order, in the direction of the arrows. The clock starts at take-off.">
        🏁 Race
        <select value={race?.id ?? ''} disabled={offline} onChange={(e) => sim.send('race', { track: e.target.value || null })}>
          <option value="">No race</option>
          {Object.entries(tracks).map(([id, t]) => (
            <option key={id} value={id}>{t.title}{t.best_s !== null ? ` (best ${t.best_s.toFixed(1)} s)` : ''}</option>
          ))}
        </select>
      </label>
      {race && (
        <>
          <button disabled={offline} onClick={() => sim.send('reset')} title="Back to the start pad, clock to zero">↺ Race again</button>
          <AutopilotControls s={s} offline={offline} />
          {!s?.agile && <span className="muted">{race.tip}</span>}
        </>
      )}
      <button className="link" onClick={() => onLearn('10-rings-race')}>📖 Racing tips</button>
    </div>
  );
}

const AGILE_LABELS: Record<string, string> = {
  geometric: 'Trajectory + geometric controller',
  pid_ff: 'Trajectory + PID feedforward',
  waypoints: 'Waypoints (no plan)',
};

/** ✈ Let the autopilot fly the track: a minimum-snap trajectory through the rings, or plain waypoints. */
function AutopilotControls({ s, offline }: { s: SimState | null; offline: boolean }) {
  const [method, setMethod] = useState('geometric');
  const [tilt, setTilt] = useState(30);
  const a = s?.agile ?? null;
  if (a) {
    const err = a.error_m !== null ? ` · ${a.error_m.toFixed(2)} m from the plan` : '';
    const time = a.t_s !== null ? ` · ${a.t_s.toFixed(1)}${a.duration_s !== null ? ` / ${a.duration_s.toFixed(1)}` : ''} s` : '';
    return (
      <span className="agile-status" title="Any flying button (Hover, Land, Fly to) takes over">
        ✈ {AGILE_LABELS[a.method]}: {a.phase === 'climb' ? 'going to the start…' : `ring ${a.rings_passed}${time}${err}`}
      </span>
    );
  }
  return (
    <span className="agile-controls">
      <select value={method} disabled={offline} onChange={(e) => setMethod(e.target.value)}
        title="How the autopilot flies: one smooth planned curve (with two different controllers), or straight lines">
        {Object.entries(AGILE_LABELS).map(([k, v]) => <option key={k} value={k}>{v}</option>)}
      </select>
      <label className="inline" title="How hard it may lean: more tilt = more acceleration = a faster trajectory">
        max tilt
        <input type="number" min={10} max={45} step={5} value={tilt} disabled={offline}
          onChange={(e) => setTilt(Math.min(45, Math.max(10, Number(e.target.value) || 30)))} style={{ width: '3.5em' }} />°
      </label>
      <button disabled={offline || (s?.gps_settle_left_s ?? 0) > 0} onClick={() => sim.send('agile', { method, tilt_deg: tilt })}
        title="Plan a trajectory through the rings and fly it. The orange line is the plan.">✈ Autopilot</button>
    </span>
  );
}

const PLANNER_LABELS: Record<string, string> = {
  straight: 'Straight lines (ignores obstacles)',
  potential: 'Potential field (reactive)',
  astar: 'A* (plans ahead)',
  lidar: 'Lidar: sense & replan (knows no obstacles)',
  plan: 'flight plan',
};

const PHASE_LABELS: Record<string, string> = { gps: 'waiting for GPS to settle', takeoff: 'taking off', cruise: 'flying the route', land: 'landing' };

/** Load a course into the 3D world, and let the mission autopilot fly it (or fly it yourself). */
const EXPLORE_WORLDS: Record<string, string> = { rooms: 'A building: 4 rooms + hall', forest: 'A fenced forest: 22 trees' };
const EXPLORE_LOCAL: Record<string, string> = { dwa: 'DWA (looks at the lidar)', pursuit: 'Chase the path + brake' };
const EXPLORE_LOC: Record<string, string> = { gps: 'GPS + EKF', dead_reckoning: 'No GPS: motion sensors only', slam: 'No GPS: lidar SLAM' };
const EXPLORE_PHASE: Record<string, string> = {
  takeoff: 'taking off', explore: 'exploring', done: '✅ finished', crashed: '💥 crashed', stopped: 'stopped (you have the controls)',
  arrived: '📍 arrived', unreachable: '📍 can’t get there',
};

/** 🗺 Autonomous exploration: drop the drone into an unknown place and watch it map it alone. */
function ExploreBar({ s, offline, onLearn }: { s: SimState | null; offline: boolean; onLearn: (slug: string) => void }) {
  const [opt, setOpt] = useState({ world: 'rooms', local: 'dwa', localisation: 'gps', movers: false });
  const [clickGo, setClickGo] = useState(sim.clickToGo);
  const e = s?.explore;
  return (
    <div className="row small explore-bar">
      <span title="Drop the drone into a place it has never seen, with only its lidar, and let it map it by itself">🗺 Explore</span>
      <select value={opt.world} disabled={offline} onChange={(ev) => setOpt({ ...opt, world: ev.target.value })} title="Where to drop it">
        {Object.entries(EXPLORE_WORLDS).map(([k, v]) => <option key={k} value={k}>{v}</option>)}
      </select>
      <select value={opt.local} disabled={offline} onChange={(ev) => setOpt({ ...opt, local: ev.target.value })} title="Local planner: how it picks its velocity moment to moment">
        {Object.entries(EXPLORE_LOCAL).map(([k, v]) => <option key={k} value={k}>{v}</option>)}
      </select>
      <select value={opt.localisation} disabled={offline} onChange={(ev) => setOpt({ ...opt, localisation: ev.target.value })} title="How it knows where it is">
        {Object.entries(EXPLORE_LOC).map(([k, v]) => <option key={k} value={k}>{v}</option>)}
      </select>
      <label className="inline" title="Someone walks back and forth while it explores (orange). Yellow rings = what the drone thinks is moving; the arrow = where it will be in 1 s.">
        <input type="checkbox" checked={opt.movers} disabled={offline} onChange={(ev) => setOpt({ ...opt, movers: ev.target.checked })} /> 🚶 someone walking
      </label>
      <button className="primary" disabled={offline} onClick={() => sim.send('explore', opt)} title="Loads the world, switches on sensor noise + the Kalman filter, takes off and explores. Any flying button takes over.">
        ▶ Explore
      </button>
      <label className="inline" title="Click a spot on the ground in the 3D view: the drone finds its own way there with its lidar (any scene). Dragging still turns the view.">
        <input type="checkbox" checked={clickGo} onChange={(ev) => { sim.clickToGo = ev.target.checked; setClickGo(ev.target.checked); }} /> 📍 click the ground to send it
      </label>
      <GotoModePicker />
      <button className="link" onClick={() => onLearn('26-exploration')}>📖 Learn: exploration</button>
      {e && (
        <span className="keys">
          {EXPLORE_PHASE[e.phase] ?? e.phase} · mapped <b>{Math.round(e.coverage * 100)} %</b> · {e.goals} frontiers ·
          position error {e.est_err_m.toFixed(2)} m{e.localisation === 'slam' ? ` · ${e.scan_matches} scan matches` : ''}
          {e.brakes > 0 ? ` · braked ${e.brakes}×` : ''}
        </span>
      )}
    </div>
  );
}

function MissionBar({ s, offline, onLearn }: { s: SimState | null; offline: boolean; onLearn: (slug: string) => void }) {
  const { course, cropmaps } = useSimUi();
  const [showMap, setShowMap] = useState(false);
  const [scenarios, setScenarios] = useState<Record<string, { title: string }>>({});
  const [planner, setPlanner] = useState('astar');
  const [speed, setSpeed] = useState(1.5);
  useEffect(() => {
    api.scenarios().then((r) => setScenarios(r.scenarios)).catch(() => setScenarios({}));
  }, []);
  const m = s?.mission;
  const farm = course?.id === 'farm';
  const [planning, setPlanning] = useState(false);
  const flying = !!s && s.armed && !s.on_ground;

  return (
    <div className="mission-bar">
      {showMap && cropmaps.length > 0 && <FieldMap maps={cropmaps} onClose={() => setShowMap(false)} onLearn={(slug) => { setShowMap(false); onLearn(slug); }} />}
      {planning && <MissionPlanner onClose={() => setPlanning(false)} onLearn={(slug) => { setPlanning(false); onLearn(slug); }} />}
      <div className="row small">
        <label className="inline" title="Put obstacles and waypoints into the 3D world. The drone moves to the start point.">
          🗺 Course
          <select value={course?.id ?? ''} disabled={offline} onChange={(e) => sim.send('course', { scenario: e.target.value || null })}>
            <option value="">Free flight (no obstacles)</option>
            <option value="farm">🌾 Hillside farm (surveys, deliveries, landing pads)</option>
            {course?.explore && <option value={course.id}>🗺 {course.title} (exploring)</option>}
            {Object.entries(scenarios).map(([id, sc]) => <option key={id} value={id}>{sc.title}</option>)}
          </select>
        </label>
        <TerrainPicker offline={offline} />
        {farm && (
          <>
            <button className="primary" disabled={offline} onClick={() => setPlanning(true)} title="Say what to do (AI) or build a task list; see the route and safety checks; then fly">
              🧭 Mission planner
            </button>
            <button disabled={offline || !flying} onClick={() => sim.send('precland', { mode: 'vision' })}
              title="Land on the nearest pad (within 12 m): the down camera finds its marker and steers onto it">🎯 Land on pad (camera)</button>
            <button disabled={offline || !flying} onClick={() => sim.send('precland', { mode: 'gps' })}
              title="Land on the nearest pad using only its GPS position (compare how far off it lands, with 📡 Sensor noise + GPS drift)">GPS only</button>
            <label className="inline" title="Show what a camera under the drone sees">
              <input type="checkbox" checked={!!s?.camera && !s.camera.landing} disabled={offline} onChange={(e) => sim.send('camera', { enabled: e.target.checked })} /> 📷 Camera
            </label>
            {s?.survey && <span className="keys">📷 {s.survey.photos_taken} photos{s.survey.on_line ? ' · on a survey line' : ''}</span>}
            {s?.cropmap_busy && <span className="keys">🌱 stitching the map…</span>}
            {cropmaps.length > 0 && <button onClick={() => setShowMap(true)} title="The crop-health map stitched from the last survey's photos">🗺 Field map</button>}
          </>
        )}
        {course && !farm && !course.explore && (
          <>
            <label className="inline" title="How the autopilot gets past obstacles">
              planner
              <select value={planner} onChange={(e) => setPlanner(e.target.value)}>
                {Object.entries(PLANNER_LABELS).map(([id, label]) => <option key={id} value={id}>{label}</option>)}
              </select>
            </label>
            <label className="inline" title="Cruise speed along the route (0.3–3 m/s)">
              speed <input type="number" min={0.3} max={3} step={0.1} value={speed} onChange={(e) => setSpeed(Number(e.target.value))} /> m/s
            </label>
            <button className="primary" disabled={offline || speed < 0.3 || speed > 3}
              onClick={() => sim.send('mission', { planner, cruise_speed_m_s: speed })}
              title="Back to the start, plan a route, then the autopilot flies it">
              ▶ Fly mission
            </button>
          </>
        )}
        <label className="inline" title="Show a 360° laser scanner (72 beams, 8 m) and the map it builds while you fly. The lidar planner always uses one.">
          <input type="checkbox" checked={!!s?.lidar && !m} disabled={offline || !!m} onChange={(e) => sim.send('lidar', { enabled: e.target.checked })} /> 📡 Lidar
        </label>
        {s?.lidar && <span className="keys" title="Cells of obstacle the lidar has hit so far">map: {s.lidar.cells} cells{s.lidar.replans != null ? ` · ${s.lidar.replans} replans` : ''}</span>}
        {farm ? (
          <>
            <button className="link" onClick={() => onLearn('17-survey')}>📖 Surveys</button>
            <button className="link" onClick={() => onLearn('18-precision-landing')}>📖 Precision landing</button>
          </>
        ) : <button className="link" onClick={() => onLearn('09-exp-missions')}>📖 Learn: missions</button>}
        <button className="link" onClick={() => onLearn('15-sense-and-avoid')}>📖 Learn: sense and avoid</button>
        <span className="spacer" />
        {m && (
          <span className="mission-status">
            Autopilot ({PLANNER_LABELS[m.planner]?.split(' (')[0] ?? m.planner}): {PHASE_LABELS[m.phase] ?? m.phase}
            {m.phase === 'cruise' && ` · heading for waypoint ${Math.min(m.next_wp, m.waypoints_total)} of ${m.waypoints_total}`}
          </span>
        )}
      </div>
      {farm && (
        <p className="muted small course-legend">
          Green = fields · grey boxes = buildings (fly over them if higher, otherwise around) · red = no-fly zones (never enter) ·
          🅿 pads with a black marker ring · orange dashes = {course.site?.geofence_radius_m ?? 90} m geofence · blue rectangles = photos taken
          (orange = ArduPilot's) · yellow dashes = the planned route.{s?.no_fly ? <b className="error"> ⚠ You are inside the no-fly zone '{s.no_fly}'!</b> : null}
        </p>
      )}
      {course && !farm && (
        <p className="muted small course-legend">
          Grey boxes = obstacles ({course.obstacles[0]?.height_m ?? 4} m tall; fly above them to pass over) · orange ring on the ground = keep-out zone ·
          rings = waypoints at {course.cruise_alt_m} m (green done, yellow next) · yellow dashes = planned route. Touching a box stops the motors.
        </p>
      )}
    </div>
  );
}

/** Multi-drone: wingmen that fly with you in a shape. Settings stay through Reset; re-sent on reconnect. */
function FormationBar({ status, onLearn }: { status: string; onLearn: (slug: string) => void }) {
  const [f, setF] = useState({ count: 0, shape: 'v', spacing: 1.5, avoid: true });
  const send = (v: typeof f) => sim.send('formation', { count: v.count, shape: v.shape, spacing_m: v.spacing, avoid: v.avoid });
  const change = (patch: Partial<typeof f>) => {
    const v = { ...f, ...patch };
    setF(v);
    send(v);
  };
  useEffect(() => {
    if (status === 'open' && f.count > 0) send(f);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [status]);
  const off = status !== 'open';
  const none = f.count === 0;

  return (
    <div className="row small formation-bar">
      <label className="inline" title="Extra drones that follow you in a shape. They take off, fly, turn and land with you. Each one has its own autopilot.">
        🛩 Wingmen
        <select value={f.count} disabled={off} onChange={(e) => change({ count: Number(e.target.value) })}>
          <option value={0}>none</option>
          {[1, 2, 3, 4].map((n) => <option key={n} value={n}>{n}</option>)}
        </select>
      </label>
      <label className="inline" title="The shape they fly in, lined up with your drone's nose (Q/E turn the whole formation)">
        shape
        <select value={f.shape} disabled={off || none} onChange={(e) => change({ shape: e.target.value })}>
          <option value="v">V (like geese)</option>
          <option value="line">line (side by side)</option>
          <option value="column">column (single file)</option>
        </select>
      </label>
      <label className="inline" title="Distance between neighbours (1.5–4 m)">
        spacing
        <input type="range" min={1.5} max={4} step={0.5} value={f.spacing} disabled={off || none} onChange={(e) => change({ spacing: Number(e.target.value) })} />
        <b className="wind-num">{f.spacing.toFixed(1)}</b> m
      </label>
      <label className="inline" title="Wingmen dodge each other (sideways and up/down) and keep out of obstacles, breaking formation to follow your path through gaps. Untick to see why swarms need this: fly backwards (S) into a column.">
        <input type="checkbox" checked={f.avoid} disabled={off || none} onChange={(e) => change({ avoid: e.target.checked })} /> 🛡 avoid crashes
      </label>
      <button className="link" onClick={() => onLearn('11-formation-flight')}>📖 Learn: formation flight</button>
    </div>
  );
}

/** Live wind: changes apply at once, mid-flight, and stay through Reset and new missions. */
function WindBar({ status, onLearn }: { status: string; onLearn: (slug: string) => void }) {
  const [wind, setWind] = useState({ speed: 0, dir: 0, gust: 0 });
  const send = (w: typeof wind) => sim.send('wind', { speed_m_s: w.speed, direction_deg: w.dir, gust_m_s: w.gust });
  const change = (patch: Partial<typeof wind>) => {
    const w = { ...wind, ...patch };
    setWind(w);
    send(w);
  };
  // A fresh connection starts in calm air: send our settings again if it reconnects.
  useEffect(() => {
    if (status === 'open' && (wind.speed > 0 || wind.gust > 0)) send(wind);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [status]);
  const off = status !== 'open';

  return (
    <div className="row small wind-bar">
      <span title="Wind pushes on the drone through drag. Watch the arrow at the drone and the drift in Telemetry.">🌬 Wind</span>
      <label className="inline" title="Steady wind speed (0–12 m/s). 5 m/s is a breeze, 10 m/s is strong for a small drone.">
        <input type="range" min={0} max={12} step={0.5} value={wind.speed} disabled={off} onChange={(e) => change({ speed: Number(e.target.value) })} />
        <b className="wind-num">{wind.speed.toFixed(1)}</b> m/s
      </label>
      <label className="inline" title="Where the wind blows TOWARD (0° = east, 90° = north)">
        toward
        <input type="range" min={0} max={345} step={15} value={wind.dir} disabled={off} onChange={(e) => change({ dir: Number(e.target.value) })} />
        <b className="wind-num">{wind.dir}°</b> {compassName(wind.dir)}
      </label>
      <label className="inline" title="Typical size of random gusts on top of the steady wind (0–4 m/s)">
        gusts ±
        <input type="range" min={0} max={4} step={0.25} value={wind.gust} disabled={off} onChange={(e) => change({ gust: Number(e.target.value) })} />
        <b className="wind-num">{wind.gust.toFixed(2)}</b> m/s
      </label>
      <button disabled={off || (wind.speed === 0 && wind.gust === 0)} onClick={() => change({ speed: 0, gust: 0 })}>Calm</button>
      <button className="link" onClick={() => onLearn('07-exp-wind')}>📖 Learn: wind</button>
    </div>
  );
}

/** Say a setting change out loud (if 🔊 is on), in kid words: these settings change nothing you can hear or see at
 *  once, so say what they mean. */
function sayChange(a: Record<string, unknown>, b: Record<string, unknown>) {
  let talk = true;
  try { talk = localStorage.getItem('dronelab.voice.talk') !== '0'; } catch { /* default on */ }
  if (!talk) return;
  const line =
    a.on !== b.on ? (b.on ? 'Sensors are noisy now. The drone has to guess where it is: watch the see-through ghost.' : 'Perfect sensors. The drone knows exactly where it is.')
    : a.ekf !== b.ekf ? (b.ekf ? 'Kalman filter: a smarter guess. It learns from GPS speed too.' : 'Simple filter: an easier, rougher guess.')
    : a.gps !== b.gps ? (b.gps ? 'GPS noise is back.' : 'Perfect GPS. Only the other sensors are noisy now.')
    : a.outage !== b.outage ? (b.outage ? 'GPS lost! It can only guess from its motion sensors, and the guess drifts.' : 'GPS is back.')
    : a.glitch !== b.glitch ? (b.glitch ? 'GPS glitch: the GPS says it is five metres east. Will the drone believe it?' : 'GPS glitch over.')
    : a.level !== b.level ? `Sensor noise ${b.level} times normal.` : '';
  if (line) speak(line);
}

/** Noisy sensors on/off. With them on, the controller flies on its ESTIMATE (the ghost drone in 3D).
 *  Second row: GPS outage and the GPS-loss failsafe, with the failsafe's own settings grouped together. */
function SensorBar({ s, status, onLearn }: { s: SimState | null; status: string; onLearn: (slug: string) => void }) {
  const [sensors, setSensors] = useState({ on: false, level: 1, gps: true, outage: false, failsafe: true, drag: 0.4, tilt: 8, ekf: false, glitch: false });
  const change = (patch: Partial<typeof sensors>) => {
    const v = { ...sensors, ...patch };
    setSensors(v);
    sayChange(sensors, v);
    if (v.on !== sensors.on || v.level !== sensors.level || v.gps !== sensors.gps || v.ekf !== sensors.ekf)
      sim.send('sensors', { enabled: v.on, noise_scale: v.level, gps_noise: v.gps, estimator: v.ekf ? 'ekf' : 'complementary' });
    if (v.glitch !== sensors.glitch) sim.send('gps_glitch', { on: v.glitch });
    if (v.outage !== sensors.outage || v.failsafe !== sensors.failsafe || v.on !== sensors.on || v.drag !== sensors.drag || v.tilt !== sensors.tilt)
      sim.send('gps', { outage: v.outage, failsafe: v.failsafe, drag_n_s_m: v.drag, tilt_deg: v.tilt });
  };
  useEffect(() => {
    if (status === 'open' && sensors.on)
      sim.send('sensors', { enabled: true, noise_scale: sensors.level, gps_noise: sensors.gps, estimator: sensors.ekf ? 'ekf' : 'complementary' });
    if (status === 'open' && sensors.glitch) sim.send('gps_glitch', { on: true });
    if (status === 'open' && (sensors.outage || sensors.drag !== 0.4 || sensors.tilt !== 8))
      sim.send('gps', { outage: sensors.outage, failsafe: sensors.failsafe, drag_n_s_m: sensors.drag, tilt_deg: sensors.tilt });
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [status]);
  // Follow changes made elsewhere (👁 camera navigation switches the EKF on; 🎮 Play's GPS button): the boxes show the truth.
  const liveOn = s ? s.est_pos_m !== null : null, liveEkf = s ? s.ekf !== null : null, liveOutage = s ? s.gps_outage : null;
  useEffect(() => {
    if (liveOn === null) return;
    setSensors((v) => (v.on === liveOn && (!liveOn || (v.ekf === liveEkf && v.outage === liveOutage)) ? v
      : { ...v, on: liveOn, ekf: liveOn ? !!liveEkf : v.ekf, outage: liveOn ? !!liveOutage : v.outage }));
  }, [liveOn, liveEkf, liveOutage]);
  const off = status !== 'open';
  const gpsOff = off || !sensors.on; // GPS settings only matter when the drone flies on its estimate
  const fsOff = gpsOff || !sensors.failsafe;

  return (
    <div className="sensor-bar">
      <div className="row small">
        <label className="inline" title="Off = perfect sensors: the controller knows exactly where the drone is. On = real-ish gyro, accelerometer, altimeter, compass and GPS noise, and an estimator that guesses the state from them.">
          <input type="checkbox" checked={sensors.on} disabled={off} onChange={(e) => change({ on: e.target.checked })} /> 📡 Sensor noise
        </label>
        <label className="inline" title="1 = typical hobby sensors, 3 = poor ones">
          level
          <input type="range" min={0.5} max={3} step={0.25} value={sensors.level} disabled={gpsOff} onChange={(e) => change({ level: Number(e.target.value) })} />
          <b className="wind-num">{sensors.level.toFixed(2)}</b>×
        </label>
        <label className="inline" title="Untick for a perfect GPS while the other sensors (gyro, accelerometer, altimeter, compass) stay noisy. Shows how much of the drift comes from the GPS.">
          <input type="checkbox" checked={sensors.gps} disabled={gpsOff} onChange={(e) => change({ gps: e.target.checked })} /> 🛰 GPS noise
        </label>
        <label className="inline" title="Which estimator turns the noisy readings into a state. Complementary = our simple filter with fixed trust gains. Kalman (EKF) = what ArduPilot and PX4 use: it tracks its own uncertainty, learns the gyro bias and rejects readings that disagree too much.">
          filter
          <select value={sensors.ekf ? 'ekf' : 'complementary'} disabled={gpsOff} onChange={(e) => change({ ekf: e.target.value === 'ekf' })}>
            <option value="complementary">Complementary</option>
            <option value="ekf">Kalman (EKF)</option>
          </select>
        </label>
        <button className="link" onClick={() => onLearn('08-exp-sensor-noise')}>📖 Learn: sensors, GPS and failsafe</button>
        <button className="link" onClick={() => onLearn('24-kalman-filter')}>📖 Learn: Kalman filter</button>
        <button className="link" onClick={() => onLearn('33-visual-odometry')}>📖 Learn: flying without GPS</button>
        <button className="link" onClick={() => onLearn('35-loop-closure')}>📖 Learn: loop closure</button>
      </div>
      <div className="row small">
        <label className="inline" title="No GPS fixes at all (jamming, indoors, under a bridge). Position then comes from the motion sensors only, and drifts away fast.">
          <input type="checkbox" checked={sensors.outage} disabled={gpsOff} onChange={(e) => change({ outage: e.target.checked })} /> 📵 GPS outage
        </label>
        <label className="inline" title="A downward camera + rangefinder: how far the ground slides between pictures tells the drone how it moves (fused into the Kalman filter). With it, a GPS outage needn't stop position hold. Switches on the EKF if needed.">
          👁 camera
          <select value={s?.flow?.method ?? 'off'} disabled={off} onChange={(e) => sim.send('flow', { method: e.target.value })}>
            <option value="off">off</option>
            <option value="flow">optical flow</option>
            <option value="keyframe">keyframe VO</option>
          </select>
        </label>
        <label className="inline" title="Loop closure: keep a little map tile of the ground every 1.5 m; when the drone is back somewhere it has been, it recognises it and corrects the camera's drift (needs 👁 camera on).">
          <input type="checkbox" checked={s?.flow ? !!s.loop : true} disabled={off || !s?.flow} onChange={(e) => sim.send('loop', { on: e.target.checked })} /> 🔁 recognise places
        </label>
        <label className="inline" title="Every GPS fix jumps 5 m east (multipath, a bad satellite). The complementary filter follows it, so the drone flies 5 m west. The EKF's innovation gate rejects it, for up to 10 s.">
          <input type="checkbox" checked={sensors.glitch} disabled={gpsOff} onChange={(e) => change({ glitch: e.target.checked })} /> ⚡ GPS glitch
        </label>
        <span className={`failsafe-group ${fsOff ? 'is-off' : ''}`}>
          <label className="inline" title="On GPS loss: after 1 s, stop trusting the drifting position. Hold level and altitude instead (missions are aborted). Untick to see what happens if the drone keeps trusting it.">
            <input type="checkbox" checked={sensors.failsafe} disabled={gpsOff} onChange={(e) => change({ failsafe: e.target.checked })} /> 🛟 Failsafe
          </label>
          <label className="inline" title="Extra air drag while the failsafe is active, so the drone coasts to a stop when you let go of W/A/S/D. Not real physics (a 'training wheels' helper): 0 = a real drone, which coasts until you counter-steer. The drone's own drag is 0.1. Needs the failsafe ticked.">
            drag
            <input type="range" min={0} max={1} step={0.1} value={sensors.drag} disabled={fsOff} onChange={(e) => change({ drag: Number(e.target.value) })} />
            <b className="wind-num">{sensors.drag.toFixed(1)}</b> N·s/m{sensors.drag === 0 && ' (real)'}
          </label>
          <label className="inline" title="How far a full W/A/S/D press tilts the drone in failsafe. More tilt = it speeds up faster (and is harder to stop). Needs the failsafe ticked.">
            tilt
            <input type="range" min={2} max={20} step={1} value={sensors.tilt} disabled={fsOff} onChange={(e) => change({ tilt: Number(e.target.value) })} />
            <b className="wind-num">{sensors.tilt}</b>°
          </label>
        </span>
        <span className="muted">
          {!sensors.on
            ? 'Tick 📡 Sensor noise first: with perfect sensors the drone always knows where it is, so GPS settings change nothing.'
            : !sensors.failsafe
              ? 'Failsafe off: on GPS loss the drone keeps trusting its drifting position (drag and tilt unused).'
              : 'Failsafe: 1 s after GPS is lost it holds level + height, and W/A/S/D tilt the drone.'}
        </span>
      </div>
      {sensors.on && s?.ekf && <EkfLine h={s.ekf} />}
      {sensors.on && <p className="muted small">Ghost outline = where the drone <i>thinks</i> it is. The controller steers the ghost, not the real drone. On the ground it averages GPS for 5 s before it may take off.</p>}
    </div>
  );
}

/** One line of EKF health: its own uncertainty, the gyro bias it learnt, and the GPS gate (like ArduPilot's XKF4). */
function EkfLine({ h }: { h: EkfHealth }) {
  const pos = Math.hypot(h.sigma.pos_m[0], h.sigma.pos_m[1]);
  const ratio = h.test_ratio.gps_pos;
  const deg = 180 / Math.PI;
  return (
    <p className="small ekf-line">
      🧮 EKF: thinks it's within <b>±{(2 * pos).toFixed(2)} m</b> (2σ) · tilt ±{(2 * Math.max(h.sigma.att_rad[0], h.sigma.att_rad[1]) * deg).toFixed(1)}° ·
      gyro bias learnt {(h.gyro_bias_rad_s[0] * deg).toFixed(2)}°/s ·{' '}
      <span className={ratio > 1 ? 'ekf-reject' : ''} title="GPS innovation squared over (5 sigma) squared. Above 1 = the fix is rejected (ArduPilot logs the same as XKF4.SP).">
        GPS test {ratio.toFixed(2)}{ratio > 1 ? ' ✋ rejected' : ''}
      </span>{' '}
      · rejected {h.rejected.gps_pos ?? 0} fixes{h.gps_resets + h.vel_resets > 0 ? `, ${h.gps_resets + h.vel_resets} reset(s)` : ''}
    </p>
  );
}

/** 🔋 Battery on/off for the current drone (a Drone Builder design brings its own). */
function BatteryBar({ s, offline, onLearn }: { s: SimState | null; offline: boolean; onLearn: (slug: string) => void }) {
  const [cfg, setCfg] = useState({ cells: 3, capacity_mah: 3000, drain_speedup: 1 });
  const on = !!s?.battery;
  const send = (enabled: boolean, c = cfg) => sim.send('battery', { enabled, ...c });
  const change = (patch: Partial<typeof cfg>) => {
    const c = { ...cfg, ...patch };
    setCfg(c);
    if (on) send(true, c);
  };
  return (
    <div className="row small battery-row">
      <label className="inline" title="Fly on a LiPo battery: it drains, its voltage sags under load (less thrust), and the failsafe brings the drone home when it's low">
        <input type="checkbox" checked={on} disabled={offline} onChange={(e) => send(e.target.checked)} /> 🔋 Battery
      </label>
      {on && s?.battery ? (
        <span className="keys">{s.battery.cells}S {s.battery.capacity_mah} mAh · {s.battery.soc_pct.toFixed(0)} % · {s.battery.voltage_v.toFixed(1)} V{s.battery.drain_speedup > 1 ? ` · drains ${s.battery.drain_speedup}× fast` : ''} (Reset = fresh battery)</span>
      ) : (
        <>
          <select value={cfg.cells} disabled={offline} onChange={(e) => change({ cells: Number(e.target.value) })}>{[2, 3, 4, 6].map((c) => <option key={c} value={c}>{c}S</option>)}</select>
          <select value={cfg.capacity_mah} disabled={offline} onChange={(e) => change({ capacity_mah: Number(e.target.value) })}>{[1300, 2200, 3000, 5000].map((c) => <option key={c} value={c}>{c} mAh</option>)}</select>
          <select value={cfg.drain_speedup} disabled={offline} onChange={(e) => change({ drain_speedup: Number(e.target.value) })} title="Drain faster than real life to see the low-battery failsafe sooner">
            <option value={1}>real time</option><option value={5}>5× faster</option><option value={10}>10× faster</option>
          </select>
        </>
      )}
      <button className="link" onClick={() => onLearn('16-battery-and-builder')}>📖 Learn: batteries</button>
    </div>
  );
}

const WORLD = '__openworld';

/** 🏔 Fly over hills or a real place downloaded with `python -m backend.terrain_fetch` (replaces any course). */
export function TerrainPicker({ offline }: { offline: boolean }) {
  const { terrain, openworld } = useSimUi();
  const places = useTerrains();
  const pick = (v: string) => {
    if (v === WORLD) sim.send('openworld', { on: true });
    else if (!v && openworld) sim.send('openworld', { on: false });
    else sim.send('terrain', { id: v || null });
  };
  return (
    <label className="inline" title="Real ground instead of a flat plane: altitude is measured from HOME, like a real barometer, so fly over a hill at 10 m and you may hit it. Add your own place with: .venv/bin/python -m backend.terrain_fetch --lat .. --lon .. --name myfield. 🌍 Open world: endless flat countryside with roads, villages, forests, lakes and landmarks.">
      🏔 Terrain
      <select value={openworld ? WORLD : terrain?.id ?? ''} disabled={offline} onChange={(e) => pick(e.target.value)}>
        <option value="">Flat ground</option>
        <option value={WORLD}>🌍 Open world (endless)</option>
        {places.map((p) => <option key={p.id} value={p.id}>{p.title}</option>)}
      </select>
      {terrain && <span className="muted">ground {terrain.min_m.toFixed(0)}…{terrain.max_m.toFixed(0)} m vs home</span>}
    </label>
  );
}

export function useTerrains(): { id: string; title: string; downloaded: boolean }[] {
  const [places, setPlaces] = useState<{ id: string; title: string; downloaded: boolean }[]>([]);
  useEffect(() => {
    fetch('/api/terrain').then((r) => r.json()).then(setPlaces).catch(() => setPlaces([]));
  }, []);
  return places;
}

/** 🧗 How a click-to-go may use height: around only, over at a safe height, or the 3D lidar's cheapest way. */
export function GotoModePicker() {
  const [mode, setMode] = useState(sim.gotoMode);
  const [safe, setSafe] = useState(sim.gotoSafeAlt);
  return (
    <span className="inline">
      <select value={mode} onChange={(e) => { sim.gotoMode = e.target.value as GotoMode; setMode(sim.gotoMode); }}
        title="Around: flat lidar, at flying height (can't leave a walled place). Over: climbs to the safe height and flies straight, trusting that number like a real RTL height. 3D lidar: measures how tall things are and picks around or over by energy.">
        <option value="3d">🧗 3D lidar: around or over (energy)</option>
        <option value="over">⬆ Over at a safe height</option>
        <option value="flat">↔ Around only (flat lidar)</option>
      </select>
      {mode === 'over' && (
        <label className="inline" title="Like ArduPilot's RTL_ALT_M: it must be above the tallest thing on the way. Walls here are 4 m, trees 6 m.">
          safe <input type="number" min={2} max={15} step={1} value={safe} style={{ width: 48 }}
            onChange={(e) => { sim.gotoSafeAlt = Number(e.target.value); setSafe(sim.gotoSafeAlt); }} /> m
        </label>
      )}
      <RouteNote />
    </span>
  );
}

function RouteNote() {
  const s = useThrottledState(2);
  const r = s?.explore?.route;
  if (!r) return null;
  const kj = (e: { energy_j: number } | null | undefined) => (e ? `${(e.energy_j / 1000).toFixed(1)} kJ` : '–');
  const chosen = r.route ?? r.over;
  return (
    <span className="keys" title="Energy: level flight ≈ hover power × time; climbing also lifts the weight through ~50 % efficient props, so 1 m up costs about as much as 1.5-2 m level.">
      {r.chosen === 'over' ? `⬆ over, up to ${chosen?.top_m} m` : '↔ around'} · {kj(chosen)}
      {r.mode === '3d' && ` (around ${kj(r.around)} · over ${kj(r.over)})`}
    </span>
  );
}
