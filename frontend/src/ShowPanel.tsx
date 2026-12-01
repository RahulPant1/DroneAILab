// ✨ Build a light show: pick pictures (shapes, a word, your own drawing), how many drones, and how the drones choose
// their spots (smart / greedy / random), then watch it. While it runs: the picture, the closest two drones came, and
// any collisions.

import { useRef, useState } from 'react';
import { showOptions } from './ShowView';
import { sim, useThrottledState } from './sim';

type Item = { kind: string; text?: string; drawing?: number[][][]; label: string };

const SHAPES: [string, string][] = [['heart', '❤️'], ['star', '⭐'], ['smiley', '😀'], ['circle', '⭕'], ['spiral', '🌀'], ['drone', '🚁']];
const METHODS: [string, string, string][] = [
  ['hungarian', 'Smart', 'Least total squared distance (the Hungarian algorithm): straight paths never cross.'],
  ['greedy', 'Greedy', 'Each spot grabs the nearest free drone: simple, and the paths cross.'],
  ['random', 'Random', 'Anyone goes anywhere: watch out!'],
];

/** A little drawing pad: drag to draw strokes; they're sent as [u, v] in 0..1 (v up). */
function DrawPad({ onDone }: { onDone: (strokes: number[][][]) => void }) {
  const ref = useRef<HTMLCanvasElement>(null);
  const strokes = useRef<number[][][]>([]);
  const drawing = useRef(false);
  const W = 240, H = 150;
  const point = (e: React.PointerEvent) => {
    const r = ref.current!.getBoundingClientRect();
    return [(e.clientX - r.left) / r.width, 1 - (e.clientY - r.top) / r.height];
  };
  const redraw = () => {
    const g = ref.current!.getContext('2d')!;
    g.fillStyle = '#0b1020';
    g.fillRect(0, 0, W, H);
    g.strokeStyle = '#ffd166';
    g.lineWidth = 3;
    g.lineCap = 'round';
    for (const st of strokes.current) {
      g.beginPath();
      st.forEach(([u, v], i) => (i ? g.lineTo(u * W, (1 - v) * H) : g.moveTo(u * W, (1 - v) * H)));
      g.stroke();
    }
  };
  return (
    <div className="show-draw">
      <canvas ref={ref} width={W} height={H}
        onPointerDown={(e) => { drawing.current = true; strokes.current.push([point(e)]); (e.target as HTMLElement).setPointerCapture(e.pointerId); redraw(); }}
        onPointerMove={(e) => {
          if (!drawing.current) return;
          const st = strokes.current[strokes.current.length - 1], p = point(e), q = st[st.length - 1];
          if (Math.hypot(p[0] - q[0], p[1] - q[1]) > 0.01) { st.push(p); redraw(); }
        }}
        onPointerUp={() => { drawing.current = false; }} />
      <div className="row">
        <button className="play-small" onClick={() => { strokes.current = []; redraw(); }}>Clear</button>
        <button className="play-small on" onClick={() => { const s = strokes.current.filter((x) => x.length > 1); if (s.length) onDone(s); strokes.current = []; redraw(); }}>➕ Add drawing</button>
      </div>
    </div>
  );
}

export default function ShowPanel({ onClose }: { onClose: () => void }) {
  const s = useThrottledState(5);
  const sh = s?.show ?? null;
  const [items, setItems] = useState<Item[]>([{ kind: 'heart', label: '❤️' }, { kind: 'star', label: '⭐' }]);
  const [n, setN] = useState(25);
  const [method, setMethod] = useState('hungarian');
  const [word, setWord] = useState('HI');
  const [draw, setDraw] = useState(false);
  const [paths, setPaths] = useState(showOptions.paths);
  const add = (it: Item) => setItems((xs) => (xs.length >= 6 ? xs : [...xs, it]));
  const start = () => sim.send('show', { action: 'start', n, method, program: items.map(({ kind, text, drawing }) => ({ kind, text, drawing })) });

  return (
    <div className="nav-quest show-panel">
      <div className="nav-quest-title">✨ Drone light show</div>
      {!sh || sh.done ? (
        <>
          <div className="small muted">Pictures, in order (up to 6):</div>
          <div className="show-items">
            {items.map((it, i) => (
              <button key={i} className="play-small" title="Remove" onClick={() => setItems(items.filter((_, k) => k !== i))}>{it.label} ✕</button>
            ))}
            {items.length === 0 && <span className="muted small">none yet: add some below</span>}
          </div>
          <div className="show-items">
            {SHAPES.map(([k, icon]) => <button key={k} className="play-small" onClick={() => add({ kind: k, label: icon })} title={`Add a ${k}`}>{icon}</button>)}
            <input className="show-word" value={word} maxLength={8} onChange={(e) => setWord(e.target.value)} placeholder="a word" />
            <button className="play-small" onClick={() => word.trim() && add({ kind: 'text', text: word, label: `“${word.toUpperCase()}”` })}>🔤 Add word</button>
            <button className={`play-small ${draw ? 'on' : ''}`} onClick={() => setDraw(!draw)}>✏️ Draw</button>
          </div>
          {draw && <DrawPad onDone={(d) => { add({ kind: 'drawing', drawing: d, label: '✏️' }); setDraw(false); }} />}
          <label className="small">Drones: <b>{n}</b> <input type="range" min={6} max={50} step={1} value={n} onChange={(e) => setN(Number(e.target.value))} /></label>
          <div className="show-items" title="How each drone picks its spot in the next picture">
            {METHODS.map(([k, label, tip]) => (
              <button key={k} className={`play-small ${method === k ? 'on' : ''}`} title={tip} onClick={() => setMethod(k)}>{label}</button>
            ))}
          </div>
          <div className="small muted">{METHODS.find((m) => m[0] === method)![2]}</div>
          <div className="row">
            <button className="play-small nav-fly-me" disabled={!items.length} onClick={start}>▶ Start the show</button>
            <button className="link" onClick={onClose}>close</button>
          </div>
        </>
      ) : (
        <>
          <div><b>{sh.scene}</b> <span className="muted small">({sh.scene_index + 1} of {sh.scenes.length} · {Math.round(sh.t_s)} / {Math.round(sh.total_s)} s)</span></div>
          <div className="small">
            {sh.n} drones · {METHODS.find((m) => m[0] === sh.method)![1].toLowerCase()} assignment
            <br />closest two drones so far: <b>{sh.min_sep_m?.toFixed(2) ?? '–'} m</b> <span className="muted">(propellers touch at 0.4 m)</span>
            <br />{sh.collisions ? <b className="flow-bad">💥 {sh.collisions} collision{sh.collisions > 1 ? 's' : ''}</b> : <span className="flow-ok">✅ no collisions</span>}
          </div>
          <label className="small"><input type="checkbox" checked={paths} onChange={(e) => { showOptions.paths = e.target.checked; setPaths(e.target.checked); }} /> show the plan (each drone's straight path)</label>
          <div className="row">
            <button className="play-small" onClick={() => sim.send('show', { action: 'stop' })}>⏹ Stop</button>
          </div>
        </>
      )}
    </div>
  );
}
