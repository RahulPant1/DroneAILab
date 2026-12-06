// 🎮 Play's learning games: 💡 the "why did that happen?" card, 🧩 the block-code editor and 🔧 the fix-it workbench.
// The server runs the programs and judges the test flights (backend/games/coding.py, repair.py, why.py); these panels
// only build programs, move the slider and show what happened.

import { useEffect, useRef, useState, type JSX } from 'react';
import { sim, useThrottledState, type CodeState, type FixState, type WhyCard as Why } from './sim';

// ---- 💡 why card ----
let dismissed = 0;

/** The latest card from the server, until you press "Got it". */
export function WhyCard({ hidden }: { hidden: boolean }) {
  const s = useThrottledState(4);
  const [, tick] = useState(0);
  const [more, setMore] = useState(0); // the card number whose full "why" is open
  const w: Why | null | undefined = s?.why;
  if (!w || hidden || w.n <= dismissed) return null;
  const open = more === w.n || w.short === w.text;
  return (
    <div className="why-card" role="note">
      <div className="why-head"><span className="why-icon">{w.icon}</span><b>{w.title}</b></div>
      <p>{open ? w.text : w.short}</p>
      {open && w.try && <p className="why-try">👉 {w.try}</p>}
      <div className="why-foot">
        {open && w.lesson && <span className="muted small" title="In 🔧 Engineer mode → 🧭 Learn">📖 Grown-ups: lesson {w.lesson.slice(0, 2)}</span>}
        <span className="spacer" />
        {!open && <button onClick={() => setMore(w.n)} title="The whole story, and something to try">🤔 Why?</button>}
        <button className="primary" onClick={() => { dismissed = w.n; tick((n) => n + 1); }}>Got it!</button>
      </div>
    </div>
  );
}

// ---- 🧩 the code editor ----
type Kind = 'takeoff' | 'land' | 'forward' | 'back' | 'left' | 'right' | 'up' | 'down' | 'turn_left' | 'turn_right' | 'wait' | 'repeat';
interface Block { id: number; kind: Kind; n?: number; body?: Block[] }
interface Raw { kind: Kind; n?: number; body?: Raw[] } // as saved and as sent (no ids)
const PALETTE: { kind: Kind; icon: string; name: string; n?: number; unit?: string; lo?: number; hi?: number; step?: number }[] = [
  { kind: 'takeoff', icon: '🛫', name: 'Take off' },
  { kind: 'forward', icon: '⬆', name: 'Forward', n: 3, unit: 'm', lo: 1, hi: 20, step: 1 },
  { kind: 'back', icon: '⬇', name: 'Back', n: 3, unit: 'm', lo: 1, hi: 20, step: 1 },
  { kind: 'left', icon: '⬅', name: 'Left', n: 3, unit: 'm', lo: 1, hi: 20, step: 1 },
  { kind: 'right', icon: '➡', name: 'Right', n: 3, unit: 'm', lo: 1, hi: 20, step: 1 },
  { kind: 'up', icon: '🔼', name: 'Up', n: 1, unit: 'm', lo: 1, hi: 20, step: 1 },
  { kind: 'down', icon: '🔽', name: 'Down', n: 1, unit: 'm', lo: 1, hi: 20, step: 1 },
  { kind: 'turn_left', icon: '⟲', name: 'Turn left', n: 90, unit: '°', lo: 15, hi: 180, step: 15 },
  { kind: 'turn_right', icon: '⟳', name: 'Turn right', n: 90, unit: '°', lo: 15, hi: 180, step: 15 },
  { kind: 'wait', icon: '⏳', name: 'Wait', n: 2, unit: 's', lo: 1, hi: 10, step: 1 },
  { kind: 'repeat', icon: '🔁', name: 'Repeat', n: 4, unit: 'times', lo: 2, hi: 10, step: 1 },
  { kind: 'land', icon: '🛬', name: 'Land' },
];
const SPEC = Object.fromEntries(PALETTE.map((p) => [p.kind, p]));
let nextId = 1;
const KEY = (level: string) => `dronelab.code.${level}`;

function load(level: string): Block[] {
  try {
    const raw = JSON.parse(localStorage.getItem(KEY(level)) ?? '[]') as Raw[];
    const give = (bs: Raw[]): Block[] => bs.filter((b) => SPEC[b.kind]).map((b) => ({ ...b, id: nextId++, body: b.body ? give(b.body) : undefined }));
    return give(raw);
  } catch {
    return [];
  }
}
const strip = (bs: Block[]): Raw[] => bs.map(({ kind, n, body }) => ({ kind, ...(n !== undefined ? { n } : {}), ...(body ? { body: strip(body) } : {}) }));
const countBlocks = (bs: Block[]): number => bs.reduce((a, b) => a + 1 + (b.body ? countBlocks(b.body) : 0), 0);

/** Change the list at `path` (indexes into nested repeat bodies) with `f`. */
function editAt(bs: Block[], path: number[], f: (list: Block[]) => Block[]): Block[] {
  if (!path.length) return f(bs);
  const [i, ...rest] = path;
  return bs.map((b, k) => (k === i ? { ...b, body: editAt(b.body ?? [], rest, f) } : b));
}

export function CodePanel({ code }: { code: CodeState }) {
  const [prog, setProg] = useState<Block[]>(() => load(code.level));
  const [into, setInto] = useState<number[] | null>(null); // a repeat's path: new blocks go inside it
  const level = useRef(code.level);
  useEffect(() => { // another level: its own saved program
    if (level.current !== code.level) { level.current = code.level; setProg(load(code.level)); setInto(null); }
  }, [code.level]);
  useEffect(() => { localStorage.setItem(KEY(code.level), JSON.stringify(strip(prog))); }, [prog, code.level]);
  const running = code.status === 'running';
  const n = countBlocks(prog);

  const add = (kind: Kind) => {
    const sp = SPEC[kind];
    const b: Block = { id: nextId++, kind, ...(sp.n !== undefined ? { n: sp.n } : {}), ...(kind === 'repeat' ? { body: [] } : {}) };
    setProg((p) => editAt(p, into ?? [], (list) => [...list, b]));
    if (kind === 'repeat') setInto([...(into ?? []), (into ? (pathList(prog, into)?.length ?? 0) : prog.length)]);
  };
  const run = () => sim.send('code', { action: 'run', program: strip(prog) });

  const row = (b: Block, path: number[]): JSX.Element => {
    const sp = SPEC[b.kind];
    const parent = path.slice(0, -1), i = path[path.length - 1];
    const set = (f: (list: Block[]) => Block[]) => setProg((p) => editAt(p, parent, f));
    const active = code.step && code.step.length === path.length && code.step.every((v, k) => v === path[k]);
    const isInto = into && into.length === path.length && into.every((v, k) => v === path[k]);
    return (
      <li key={b.id} className={`code-row ${active ? 'active' : ''} ${b.kind === 'repeat' ? 'repeat' : ''} ${isInto ? 'into' : ''}`}>
        <div className="code-line">
          <span className="code-icon">{sp.icon}</span>
          <span className="code-name" onClick={() => b.kind === 'repeat' && setInto(path)}
            title={b.kind === 'repeat' ? 'Click: new blocks go inside this repeat' : undefined}>{sp.name}</span>
          {b.n !== undefined && (
            <span className="code-num">
              <button disabled={running || b.n <= (sp.lo ?? 1)} onClick={() => set((l) => l.map((x, k) => (k === i ? { ...x, n: Math.max(sp.lo ?? 1, (x.n ?? 0) - (sp.step ?? 1)) } : x)))}>−</button>
              <b>{b.n}</b><span className="muted">{sp.unit}</span>
              <button disabled={running || b.n >= (sp.hi ?? 20)} onClick={() => set((l) => l.map((x, k) => (k === i ? { ...x, n: Math.min(sp.hi ?? 20, (x.n ?? 0) + (sp.step ?? 1)) } : x)))}>+</button>
            </span>
          )}
          <span className="code-tools">
            <button disabled={running || i === 0} title="Move up" onClick={() => set((l) => { const c = [...l]; [c[i - 1], c[i]] = [c[i], c[i - 1]]; return c; })}>↑</button>
            <button disabled={running} title="Delete" onClick={() => { set((l) => l.filter((_, k) => k !== i)); setInto(null); }}>✕</button>
          </span>
        </div>
        {b.kind === 'repeat' && (
          <ol className="code-body">
            {(b.body ?? []).map((c, k) => row(c, [...path, k]))}
            {isInto && <li className="code-drop">⬅ new blocks go here · <button className="link" onClick={() => setInto(null)}>done</button></li>}
            {!isInto && !(b.body ?? []).length && <li className="code-drop">empty: click “Repeat” to fill it</li>}
          </ol>
        )}
      </li>
    );
  };

  const r = code.result;
  return (
    <div className="card lesson-panel code-panel">
      <div className="lesson-head"><b>{code.icon} {code.title}</b>
        <span className="muted small">{'★'.repeat(code.best)}{'☆'.repeat(3 - code.best)}</span></div>
      <p className="small">{code.goal} <span className="muted">{code.hint}</span></p>
      <div className="code-palette">
        {PALETTE.map((p) => (
          <button key={p.kind} disabled={running} onClick={() => add(p.kind)} title={`Add “${p.name}”${into ? ' inside the repeat' : ''}`}>
            {p.icon} {p.name}
          </button>
        ))}
      </div>
      <ol className="code-prog">
        {prog.map((b, k) => row(b, [k]))}
        {!prog.length && <li className="code-drop">Click the blocks above to build your program.</li>}
      </ol>
      <div className="code-foot">
        <span className={`small ${n <= code.best_blocks ? 'good' : n <= code.par ? '' : 'muted'}`}>
          {n} blocks · ★★ ≤ {code.par} · ★★★ ≤ {code.best_blocks}
        </span>
        <span className="spacer" />
        {running
          ? <button onClick={() => sim.send('code', { action: 'stop' })}>⏹ Stop</button>
          : <>
              <button disabled={!prog.length} onClick={() => { setProg([]); setInto(null); }} title="Start again">🗑</button>
              <button className="primary" disabled={!prog.length} onClick={run}>▶ Run</button>
            </>}
      </div>
      {code.message && code.status !== 'running' && code.status !== 'idle' && !r && <p className="small">{code.message}</p>}
      {r && (
        <p className={`lesson-result ${r.finished ? 'ok' : 'bad'}`}>
          {r.finished ? <>✅ Solved with {r.blocks} blocks! <b className="stars">{'★'.repeat(r.stars)}</b>{r.stars < 3 ? <span className="muted"> {r.stars < 2 ? `★★ needs ≤ ${r.par}` : `★★★ needs ≤ ${r.best_blocks}`}</span> : null}</>
            : <>❌ Not yet: {code.status === 'error' ? code.message.replace('⚠ ', '') : `it missed ${r.missed_ring ? 'ring ' + r.missed_ring : 'the pad'}.`}</>}
        </p>
      )}
    </div>
  );
}

function pathList(bs: Block[], path: number[]): Block[] | null {
  let list: Block[] | undefined = bs;
  for (const i of path) list = list?.[i]?.body;
  return list ?? null;
}

// ---- 🔧 the fix-it workbench ----
function Chart({ g }: { g: NonNullable<FixState['result']>['graph'] }) {
  const ref = useRef<HTMLCanvasElement>(null);
  useEffect(() => {
    const c = ref.current;
    if (!c || !g.t.length) return;
    const ctx = c.getContext('2d')!;
    const W = c.width, H = c.height, pad = 22;
    ctx.clearRect(0, 0, W, H);
    const lo = Math.min(g.goal, ...g.v), hi = Math.max(g.goal, ...g.v);
    const span = Math.max(hi - lo, 0.2);
    const X = (t: number) => pad + ((W - pad - 6) * t) / Math.max(g.t[g.t.length - 1], 1e-3);
    const Y = (v: number) => H - 14 - ((H - 24) * (v - lo + 0.1 * span)) / (1.2 * span);
    ctx.strokeStyle = '#06d6a0'; ctx.setLineDash([5, 4]); ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.moveTo(pad, Y(g.goal)); ctx.lineTo(W - 6, Y(g.goal)); ctx.stroke();
    ctx.setLineDash([]); ctx.strokeStyle = '#ffd166'; ctx.lineWidth = 2; ctx.beginPath();
    g.t.forEach((t, i) => (i ? ctx.lineTo(X(t), Y(g.v[i])) : ctx.moveTo(X(t), Y(g.v[i]))));
    ctx.stroke();
    ctx.fillStyle = '#9aa5b8'; ctx.font = '10px system-ui';
    ctx.fillText(`${hi.toFixed(1)} ${g.unit}`, 2, 10); ctx.fillText(`${lo.toFixed(1)}`, 2, H - 16);
    ctx.fillText(`${g.t[g.t.length - 1].toFixed(0)} s`, W - 26, H - 2);
  }, [g]);
  return (
    <div className="fix-chart">
      <span className="small muted"><b style={{ color: '#ffd166' }}>━</b> {g.label} · <b style={{ color: '#06d6a0' }}>╌</b> where it should be</span>
      <canvas ref={ref} width={300} height={110} />
    </div>
  );
}

export function FixPanel({ fix }: { fix: FixState }) {
  const [v, setV] = useState(fix.value);
  useEffect(() => setV(fix.value), [fix.value, fix.level]);
  const testing = fix.phase === 'takeoff' || fix.phase === 'move';
  const r = fix.result;
  const send = (x: number) => { setV(x); sim.send('fix', { action: 'set', value: x }); };
  const fmt = (x: number) => `${+x.toFixed(2)}${fix.unit ? ' ' + fix.unit : ''}`;
  return (
    <div className="card lesson-panel fix-panel">
      <div className="lesson-head"><b>{fix.icon} {fix.title}</b>
        <span className="muted small">{'★'.repeat(fix.best)}{'☆'.repeat(3 - fix.best)}</span></div>
      <p className="small">{fix.story}{fix.wind_m_s ? ` 🌬 Wind: ${fix.wind_m_s} m/s.` : ''}</p>
      <label className="fix-slider">
        <span>🎚 {fix.label}: <b className="fix-value">{fmt(v)}</b></span>
        <input type="range" min={fix.lo} max={fix.hi} step={fix.step} value={v} disabled={testing}
          onChange={(e) => send(Number(e.target.value))} />
        <span className="fix-scale muted small"><span>{fmt(fix.lo)}</span><span>it came as {fmt(fix.broken)}</span><span>{fmt(fix.hi)}</span></span>
      </label>
      <div className="code-foot">
        <span className="small muted">Test flights: {fix.tries}{fix.fixed ? ' · ✅ fixed' : ''}</span>
        <span className="spacer" />
        <button className="primary" disabled={testing} onClick={() => sim.send('fix', { action: 'test' })}>
          {testing ? (fix.phase === 'takeoff' ? '🧪 Taking off…' : '🧪 Testing…') : '🧪 Test flight'}
        </button>
      </div>
      {r && !testing && (
        <div className={`lesson-result ${r.passed ? 'ok' : 'bad'}`}>
          <b>{r.passed ? '✅ ' : '❌ '}{r.headline}</b>
          {r.passed && r.stars > 0 && <b className="stars"> {'★'.repeat(r.stars)}</b>}
          <p className="small">{r.detail}</p>
          {r.way && <p className="fix-way">{r.way === 'up' ? '⬆ Try a BIGGER number' : '⬇ Try a SMALLER number'}</p>}
          {r.graph.t.length > 0 && <Chart g={r.graph} />}
          {r.passed && <p className="small">🎮 Now take off and fly it yourself: it's your tuning!</p>}
        </div>
      )}
    </div>
  );
}

/** 3D: where the test flight goes (a glowing post at the target), inside the ENU group. */
export function FixTarget() {
  const s = useThrottledState(2);
  const f = s?.fix;
  if (!f) return null;
  const [x, y] = f.target;
  return (
    <group position={[x, y, 0]}>
      <mesh position={[0, 0, 1]} rotation={[Math.PI / 2, 0, 0]}>
        <cylinderGeometry args={[0.04, 0.04, 2, 8]} />
        <meshBasicMaterial color="#06d6a0" />
      </mesh>
      <mesh position={[0, 0, 2]}>
        <sphereGeometry args={[0.15, 16, 12]} />
        <meshBasicMaterial color="#06d6a0" transparent opacity={0.8} />
      </mesh>
      <mesh position={[0, 0, 0.02]}>
        <ringGeometry args={[0.35, 0.5, 32]} />
        <meshBasicMaterial color="#06d6a0" />
      </mesh>
    </group>
  );
}
