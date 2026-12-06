// 🎮 Play mode: the 3D world fills the screen, with a few big buttons on top. For kids (and for just flying).
// Everything else (panels, sliders, telemetry) is in 🔧 Engineer mode, one click away.

import { useEffect, useRef, useState } from 'react';
import CameraView from './CameraView';
import { useKeyboardSticks } from './Controls';
import FlowView from './FlowView';
import { SpeedLines, onShake } from './Fx';
import { useGamepad } from './gamepad';
import NavHud from './NavHud';
import Recordings from './Recordings';
import ShowPanel from './ShowPanel';
import SpeedPicker from './Speed';
import { WeatherPicker } from './Weather';
import { RaceHud } from './RaceView';
import Scene from './Scene';
import { sim, useSimUi, useThrottledState } from './sim';
import { onSoundChange, setSoundOn, soundOn, useMotorHum } from './sounds';
import ChaseCards from './ChaseHud';
import TrailCards from './TrailHud';
import { speak, useVoice } from './Voice';
import { Hangar, WorldMap } from './WorldMap';
import { CodePanel, FixPanel, WhyCard } from './Lessons';

type SceneCard = { id: string; icon: string; label: string; tip: string; run: () => void };
const FREE_FLY: SceneCard = { id: 'free', icon: '🎈', label: 'Free fly', tip: 'Just you, the drone and a big field',
  run: () => { sim.send('race', { track: null }); sim.send('course', { scenario: null }); } };
// 🎬 the scene picker: the games are levels on the 🗺 world map (WorldMap.tsx); these places are always open.
// Real-world places (downloaded terrain, maps from survey photos) are in 🔧 Engineer: they're for learning, not play.
const EXPLORE: SceneCard[] = [
  { id: 'world', icon: '🌍', label: 'Open world', tip: 'Fly anywhere: villages, a lake, landmarks, coins', run: () => sim.send('openworld', { on: true }) },
  { id: 'explore', icon: '🏠', label: 'A house', tip: 'The drone maps a house by itself, with people walking about', run: () => sim.send('explore', { world: 'rooms', local: 'dwa', localisation: 'gps', movers: true }) },
  { id: 'forest', icon: '🌲', label: 'A forest', tip: 'The drone maps a forest by itself', run: () => sim.send('explore', { world: 'forest', local: 'dwa', localisation: 'gps', movers: false }) },
  { id: 'hills', icon: '🏔', label: 'Hills', tip: 'Fly over hills: watch your height above the ground', run: () => sim.send('terrain', { id: 'hills' }) },
];

// The keys, and what to say for the same thing (one word is enough; add a number for metres: "left 3")
const CHEATS: [string, string][] = [
  ['T', 'take off'], ['W ↑', 'forward'], ['S ↓', 'back'], ['A ←', 'left'], ['D →', 'right'], ['R', 'up'], ['F', 'down'],
  ['Q', 'turn left'], ['E', 'turn right'], ['H', 'stop'], ['L', 'land'], ['', 'much higher'], ['', 'go to 20 metres'], ['', 'come home'], ['', 'add a friend'], ['1-4', 'faster / slower'], ['', 'turn around'],
];

// 🎮 controller buttons, as printed on an Xbox pad (PlayStation: A = ✕, B = ○, X = □, Y = △)
const PAD_HELP: [string, string][] = [['A', 'take off'], ['B', 'land'], ['X', 'stop'], ['Y', 'come home'], ['LB', 'slower'], ['RB', 'faster']];
const HELP_FLIGHTS = 3; // ⌨ the key / controller help shows for the first few take-offs, then gets out of the way
const FLIGHTS_KEY = 'dronelab.play.flights', HELP_KEY = 'dronelab.play.keyhelp'; // keyhelp: 'on' | 'off' | unset = auto

/** ⌨ Show the key help? Yes for the first HELP_FLIGHTS take-offs, unless switched on/off in the ⚙ menu. */
function useKeyHelp(flying: boolean): [boolean, (on: boolean) => void] {
  const [choice, setChoice] = useState(() => localStorage.getItem(HELP_KEY));
  const [flights, setFlights] = useState(() => Number(localStorage.getItem(FLIGHTS_KEY) ?? 0) || 0);
  const was = useRef(flying);
  useEffect(() => {
    if (flying && !was.current) {
      const n = flights + 1;
      localStorage.setItem(FLIGHTS_KEY, String(n));
      setFlights(n);
    }
    was.current = flying;
  }, [flying, flights]);
  const set = (on: boolean) => { const c = on ? 'on' : 'off'; localStorage.setItem(HELP_KEY, c); setChoice(c); };
  return [choice === 'on' || (choice !== 'off' && flights < HELP_FLIGHTS), set];
}

let playSpeedSet = false; // 🚶 Play has set its starting speed (once per page load)

/** 🦆 Friends (wingmen) that fly with you: − sends one home, + brings one more (0 to 4). */
function FriendsCard({ disabled, count, shape }: { disabled: boolean; count: number; shape: string }) {
  const set = (n: number) => sim.send('formation', { count: n, shape, spacing_m: 1.5, avoid: true });
  return (
    <div className="play-card play-friends" title="Friends fly with you in a V and dodge each other. Or say “add a friend” / “remove a friend”.">
      <span className="play-card-icon">🦆</span>
      <span className="play-friends-label">Friends</span>
      <button disabled={disabled || count <= 0} onClick={() => set(count - 1)} title="Send one friend home">−</button>
      <b className="play-friends-n">{count}</b>
      <button disabled={disabled || count >= 4} onClick={() => set(count + 1)} title="Bring one more friend (4 at most)">+</button>
    </div>
  );
}

/** 🔊 Game sounds and the motors' hum: on or off (remembered). */
function useSound(): [boolean, (on: boolean) => void] {
  const [on, setOn] = useState(soundOn);
  useEffect(() => onSoundChange(() => setOn(soundOn())), []);
  return [on, setSoundOn];
}

function toggleFullscreen() {
  if (document.fullscreenElement) document.exitFullscreen().catch(() => undefined);
  else document.documentElement.requestFullscreen().catch(() => undefined);
}

/** 🎬 Pick a scene: the 🗺 world map of games, then the places that are always open. A pop-up that scrolls if the
 *  screen is short, so nothing falls off the bottom. */
function ScenePicker({ disabled, friends, shape, onShow, onHangar, onClose }: {
  disabled: boolean; friends: number; shape: string; onShow: () => void; onHangar: () => void; onClose: () => void;
}) {
  const card = (sc: SceneCard) => (
    <button key={sc.id} className="play-card" disabled={disabled} title={sc.tip} onClick={() => { sc.run(); onClose(); }}>
      <span className="play-card-icon">{sc.icon}</span>{sc.label}
    </button>
  );
  return (
    <div className="play-picker">
      <div className="play-picker-head">
        <b>🗺 Where do you want to fly?</b>
        <span className="spacer" />
        <button className="play-small" onClick={() => { onHangar(); onClose(); }} title="Spend your coins on looks for the drone">🏪 Hangar</button>
        <button className="play-small" onClick={onClose} title="Close">✕</button>
      </div>
      <WorldMap disabled={disabled} onPlay={onClose} />
      <div className="play-picker-group">🎈 Free play: always open</div>
      <div className="play-picker-grid">
        {[FREE_FLY, ...EXPLORE].map(card)}
        <button className="play-card" disabled={disabled} title="Up to 50 drones draw pictures in the night sky" onClick={() => { onShow(); onClose(); }}>
          <span className="play-card-icon">✨</span>Light show
        </button>
        <FriendsCard disabled={disabled} count={friends} shape={shape} />
      </div>
    </div>
  );
}

/** ⚙ The small switches (sound, camera, videos, full screen) in one menu, with words instead of bare icons. */
function PlayMenu({ sound, setSound, cam, setCam, keys, setKeys, onVideos, onClose }: {
  sound: boolean; setSound: (on: boolean) => void; cam: 'behind' | 'free'; setCam: (c: 'behind' | 'free') => void;
  keys: boolean; setKeys: (on: boolean) => void; onVideos: () => void; onClose: () => void;
}) {
  return (
    <div className="play-menu" onMouseLeave={onClose}>
      <button className="play-small" onClick={() => setSound(!sound)} title="Game sounds and the motors' hum">
        {sound ? '🔊 Sounds: on' : '🔇 Sounds: off'}
      </button>
      <button className="play-small" onClick={() => setCam(cam === 'behind' ? 'free' : 'behind')}
        title="Turns with the drone: starts behind it, so its left is the screen's left; drag to look from another angle, scroll to zoom. Free: the view doesn't turn when the drone does.">
        {cam === 'behind' ? '🎥 Camera: turns with the drone' : '🔭 Camera: free'}
      </button>
      <button className="play-small" onClick={() => setKeys(!keys)} title="The keys (or controller buttons) and what to say, under the big buttons">
        {keys ? '⌨ Key help: shown' : '⌨ Key help: hidden'}
      </button>
      <button className="play-small" onClick={() => { onVideos(); onClose(); }} title="Your flight videos (record with ⏺ Rec, bottom left)">🎬 My videos</button>
      <button className="play-small" onClick={() => { toggleFullscreen(); onClose(); }} title="Esc to leave">⛶ Full screen</button>
      <span className="play-menu-note" title="Like real aircraft">
        Lights: <b style={{ color: '#ef476f' }}>● red = left</b> · <b style={{ color: '#06d6a0' }}>● green = right</b>
      </span>
    </div>
  );
}

export default function Play({ armLength }: { armLength: number }) {
  useKeyboardSticks(2);
  const s = useThrottledState(5);
  const { course, race, terrain, openworld, trail, status } = useSimUi();
  // 🎮 in Play a crash puts you back at a safe spot after 2 s (Engineer keeps the crash, to look at it)
  useEffect(() => {
    if (status !== 'open') return;
    sim.send('auto_retry', { on: true });
    return () => sim.send('auto_retry', { on: false });
  }, [status]);
  // 🚶 Play starts at Normal speed (4 m/s): Cine (1.5 m/s) felt too slow for a game. Once per page load,
  // so a speed you pick yourself stays (the server keeps it across resets and Play <-> Engineer).
  useEffect(() => {
    if (status !== 'open' || playSpeedSet) return;
    playSpeedSet = true;
    sim.send('cruise', { speed_m_s: 4 });
  }, [status]);
  const [shaking, setShaking] = useState(false); // 💥 a short screen shake on a crash
  useEffect(() => onShake(() => { setShaking(true); window.setTimeout(() => setShaking(false), 450); }), []);
  const [sound, setSound] = useSound();
  useMotorHum(sound);
  const v = useVoice();
  const pad = useGamepad(); // 🎮 a controller is connected: show its buttons instead of the keys
  const [cam, setCam] = useState<'behind' | 'free'>('behind');
  const [scenesOpen, setScenesOpen] = useState(true); // 🎬 open at the start: "where do you want to fly?"
  const [menuOpen, setMenuOpen] = useState(false); // ⚙ sounds, camera, videos, full screen
  const [showOpen, setShowOpen] = useState(false); // ✨ the light-show builder
  const [videosOpen, setVideosOpen] = useState(false); // 🎬 your flight videos
  const [hangarOpen, setHangarOpen] = useState(false); // 🏪 looks for the drone
  const showing = !!s?.show && !s.show.done;
  useEffect(() => {
    if (showing) setCam('free'); // the spectators' view (ShowView puts the camera at home, looking east)
  }, [showing]);
  const flying = !!s && (s.mode === 'takeoff' || s.mode === 'hover' || s.mode === 'mission' || s.mode === 'precland' || (!!s.explore && (s.explore.phase === 'explore' || s.explore.phase === 'takeoff')) || !!s.agile);
  const [keyHelp, setKeyHelp] = useKeyHelp(flying); // ⌨ the help strips: first flights only, then ⚙ menu
  useEffect(() => {
    if (flying) setScenesOpen(false); // out of the way once you're in the air
  }, [flying]);
  // short, on one line: the panels on the left already give a game's details
  const where = s?.code ? `🧩 ${s.code.title}` : s?.fix ? `🔧 ${s.fix.title}` : s?.chase ? '🎯 Chase' : s?.trail && trail ? '🗺 Adventure trail' : race ? `🏁 ${race.title}` : course ? course.title : terrain ? `🏔 ${terrain.title}` : openworld ? '🌍 Open world' : '🎈 Free fly';
  const hint = s?.code ? (s.code.status === 'running' ? '🧩 Your program is flying the drone' : '🧩 Build your program on the left, then press ▶ Run')
    : s?.fix && s.fix.phase !== 'idle' ? '🧪 Test flight: watch how it flies'
    : s?.fix && !flying ? '🔧 Move the slider, then press 🧪 Test flight'
    : flying ? 'Press 🎙 Talk and say where to go: “forward 5”, “up”, “come home”' : 'Press 🎙 Talk and say “take off”!';
  const reply = v.busy || (v.reply ? v.reply.say : hint);
  const guessOff = s?.est_pos_m ? Math.hypot(s.est_pos_m[0] - s.pos_m[0], s.est_pos_m[1] - s.pos_m[1], s.est_pos_m[2] - s.pos_m[2]) : 0;
  // say "Arrived!" / "Can't get there" out loud
  const spoken = useRef('');
  useEffect(() => {
    const m = s?.message ?? '';
    if (m.startsWith('📍') && m !== spoken.current) {
      spoken.current = m;
      if (v.talk && !m.startsWith('📍 Going')) speak(m.replace('📍', ''));
    }
  }, [s?.message, v.talk]);

  return (
    <main className="play">
      <div className={`canvas-wrap play-canvas ${shaking ? 'shake' : ''}`}>
        <Scene armLength={armLength} follow={cam === 'free' && !hangarOpen} chase={cam === 'behind' || hangarOpen} toy
          onGroundClick={(x, y) => { sim.goto(x, y); if (v.talk) speak('On my way!'); }} />
        <RaceHud />
        <SpeedLines />
        {s?.retry_in_s != null && (
          <div className="play-retry">💫 Oops! Back at a safe spot in {Math.max(0.1, s.retry_in_s).toFixed(1)} s</div>
        )}
        <TrailCards talk={v.talk} />
        <ChaseCards talk={v.talk} />
        {videosOpen && <div className="play-modal" onClick={() => setVideosOpen(false)}><div onClick={(e) => e.stopPropagation()}><Recordings onClose={() => setVideosOpen(false)} /></div></div>}
        {hangarOpen ? <div className="nav-left"><Hangar onClose={() => setHangarOpen(false)} /></div>
          : s?.code ? <div className="nav-left lesson-left"><CodePanel code={s.code} /></div>
          : s?.fix ? <div className="nav-left lesson-left"><FixPanel fix={s.fix} /></div>
          : showOpen ? <div className="nav-left"><ShowPanel onClose={() => setShowOpen(false)} /></div> : <NavHud />}
        <WhyCard hidden={scenesOpen || hangarOpen} />
        <FlowView />
        <CameraView />

        <div className="play-top">
          <span className="play-where" title={where}>{where}</span>
          <span className="play-status">
            {s ? (flying ? `✈ flying · ${s.pos_m[2].toFixed(1)} m up` : s.on_ground ? '🛬 on the ground' : '…') : 'connecting…'}
            {s?.terrain_agl_m !== undefined && flying && Math.abs(s.pos_m[2] - s.terrain_agl_m) > 0.5 && (
              <b style={{ color: s.terrain_agl_m < 3 ? '#ef476f' : undefined }}
                title="Altitude is measured from home (the take-off spot). Over a hill the ground is closer than that!">
                {' '}· {s.terrain_agl_m.toFixed(1)} m above the ground{s.terrain_agl_m < 3 ? ' ⚠ hill!' : ''}
              </b>
            )}
            {s?.explore && !s.explore.target && ` · mapped ${Math.round(s.explore.coverage * 100)} %`}
          </span>
          {guessOff >= 0.5 && (
            <span className="play-status play-guess" title="With noisy sensors the drone only GUESSES where it is (the see-through ghost). This is how far its guess is from the truth.">
              🎯 its guess is <b>{guessOff.toFixed(1)} m</b> off
            </span>
          )}
          <span className="spacer" />
          <span className="play-group" title="How fast W/A/S/D fly, in metres per second. Keys 1-4.">
            <span className="play-group-label">Speed</span>
            <SpeedPicker current={s?.cruise_m_s} compact disabled={v.offline} />
          </span>
          <WeatherPicker />
          {s?.purse && (
            <button className="play-small play-purse" onClick={() => { setHangarOpen(!hangarOpen); setShowOpen(false); }}
              title="★ stars on the world map · 🪙 coins to spend in the 🏪 Hangar">
              <span className="wmap-gold">★</span> {s.purse.stars} · 🪙 {s.purse.coins}
            </button>
          )}
          <span className="play-menu-wrap">
            <button className={`play-small ${menuOpen ? 'on' : ''}`} onClick={() => setMenuOpen(!menuOpen)} title="Sounds, camera, your videos, full screen">⚙</button>
            {menuOpen && <PlayMenu sound={sound} setSound={setSound} cam={cam} setCam={setCam} keys={keyHelp} setKeys={setKeyHelp}
              onVideos={() => setVideosOpen(true)} onClose={() => setMenuOpen(false)} />}
          </span>
          <button className={`play-small play-scenes-btn ${scenesOpen ? 'on' : ''}`} onClick={() => { setScenesOpen(!scenesOpen); setMenuOpen(false); }}
            title="Pick a game or a place to fly">
            🎬 Scenes {scenesOpen ? '▴' : '▾'}
          </button>
        </div>

        {scenesOpen && (
          <ScenePicker disabled={v.offline} friends={s?.formation?.count ?? 0} shape={s?.formation?.shape ?? 'v'}
            onShow={() => { setShowOpen(true); setHangarOpen(false); }} onHangar={() => { setHangarOpen(true); setShowOpen(false); }}
            onClose={() => setScenesOpen(false)} />
        )}

        <div className="play-bottom">
          <div className={`play-reply ${v.reply?.pending ? 'pending' : ''}`}>
            {v.reply && !v.busy && <span className="play-heard">“{v.reply.heard}”</span>}
            <b>{v.recording && !v.talking && !v.busy ? 'Say a command. It goes by itself when you stop talking. No need to press again.' : reply}</b>
            {s?.message && s.message !== reply && <span className="play-heard">{s.message}</span>}
          </div>
          <div className="play-buttons">
            <button className={`play-btn talk ${v.recording ? 'recording' : ''} ${v.talking ? 'hearing' : ''}`} disabled={!v.canTalk && !v.recording}
              onClick={v.toggle} title={v.mic?.ok ? 'Press and talk: it goes when you stop talking' : v.mic?.detail}>
              {v.recording ? (v.talking ? '🔴 Hearing you…' : '👂 Just talk…') : '🎙 Talk'}
            </button>
            <button className={`play-btn small ${v.handsFree ? 'on' : ''}`} disabled={!v.canTalk} onClick={() => v.setHandsFree(!v.handsFree)}
              title="Hands-free: keeps listening; every time you stop talking, the command goes. Press again to stop listening.">
              🎧 {v.handsFree ? 'Hands-free ON' : 'Hands-free'}
            </button>
            {v.reply?.pending && <button className="play-btn go" onClick={() => v.send('go')}>▶ Go!</button>}
            <button className="play-btn" disabled={v.offline || flying} onClick={() => sim.send('takeoff', { alt_m: 2 })}>🛫 Take off</button>
            <button className="play-btn" disabled={v.offline || !flying} onClick={() => sim.send('land')}>🛬 Land</button>
            <button className="play-btn" disabled={v.offline || !flying} onClick={() => v.send('come home')}>🏠 Home</button>
            <button className="play-btn stop" disabled={v.offline} onClick={() => v.send('stop')}>✋ Stop</button>
            <button className="play-btn small" onClick={() => sim.send('reset')} title="Back on the ground at the start">↺</button>
          </div>
          {keyHelp && <div className="play-keys">👆 Click the ground: it finds its own way there · drag to look around · scroll to zoom
            {!pad && ' · 🎮 got a game controller? Plug it in and press any button'}</div>}
          {!keyHelp ? null : pad ? (
            <div className="play-cheats play-pad" title={pad}>
              <span className="play-cheat">🎮 <b>Left stick</b> up / down + turn</span>
              <span className="play-cheat"><b>Right stick</b> forward / back + sideways</span>
              {PAD_HELP.map(([b, what]) => <span key={b} className="play-cheat"><kbd className={`pad-${b}`}>{b}</kbd> {what}</span>)}
            </div>
          ) : (
            <div className="play-cheats" title="Each key, and what to say instead">
              {CHEATS.map(([keys, say]) => (
                <span key={say} className="play-cheat"><kbd>{keys}</kbd> “{say}”</span>
              ))}
            </div>
          )}
        </div>
      </div>
    </main>
  );
}
