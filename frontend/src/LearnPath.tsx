// 🧭 Learn: the lessons and Lab experiments in the order to learn them (six stages), with ✔ progress.
// Each step: read the lesson, run its Lab experiment, try it in the app, tick it once you can answer its self-check.

import { useEffect, useState } from 'react';
import { playApi, type Licence } from './looks';
import { setDone, useDone, usePath, type PathStep } from './learnPath';

export default function LearnPath({ onLearn, onOpenLab }: { onLearn: (slug: string) => void; onOpenLab: (id: string) => void }) {
  const stages = usePath();
  const done = useDone();
  const [open, setOpen] = useState<Record<string, boolean>>({});
  const [lics, setLics] = useState<Licence[]>([]); // 🪪 earned in 🎮 Play: each one points at a stage here
  useEffect(() => { playApi.map().then((m) => setLics(m.licences)).catch(() => undefined); }, []);
  if (!stages) return <p className="muted path-page">Loading the learning path…</p>;
  if (!stages.length) return <p className="muted path-page">Couldn't load the learning path (is the server running?).</p>;

  const core = (st: { steps: PathStep[] }) => st.steps.filter((s) => !s.extra);
  const all = stages.flatMap(core);
  const doneCount = all.filter((s) => done.has(s.lesson)).length;
  const next = all.find((s) => !done.has(s.lesson));
  const nextStage = stages.find((st) => st.steps.includes(next as PathStep));
  // a stage is open if you opened it, or (until you choose) if it holds the next step
  const isOpen = (id: string) => open[id] ?? id === nextStage?.id;

  const step = (s: PathStep) => {
    const ok = done.has(s.lesson);
    return (
      <li key={s.lesson} className={`path-step ${ok ? 'done' : ''} ${s === next ? 'next' : ''}`}>
        <label className="path-tick" title="Tick it when you can answer the lesson's self-check without looking">
          <input type="checkbox" checked={ok} onChange={(e) => setDone(s.lesson, e.target.checked)} />
        </label>
        <div className="path-body">
          <button className="link path-lesson" onClick={() => onLearn(s.lesson)}>📖 {s.title}</button>
          {s.extra && <span className="path-extra" title="Fun and useful, but not needed for the next stage">extra</span>}
          <div className="path-do">
            {s.labs.map((l) => (
              <button key={l.id} className="path-lab" onClick={() => onOpenLab(l.id)} title={`Open Lab experiment ${l.number}`}>
                🧪 Lab {l.number}: {l.title}
              </button>
            ))}
            {s.try && <span className="path-try">✈ {s.try}</span>}
          </div>
        </div>
      </li>
    );
  };

  return (
    <div className="path-page">
      <header className="path-head">
        <div>
          <h2>🧭 Learning path</h2>
          <p className="muted">
            Six stages, from how a drone flies to the real autopilot software that flies a Pixhawk. For each step: read the
            lesson, write down what you expect, run the Lab and compare, try it in the app, then tick it when you can answer
            the lesson's self-check without looking.
          </p>
        </div>
        <div className="path-total">
          <b>{doneCount}</b> of {all.length} done
          <div className="path-bar"><span style={{ width: `${(100 * doneCount) / all.length}%` }} /></div>
          {next ? (
            <button className="primary" onClick={() => onLearn(next.lesson)}>▶ Next: {next.title}</button>
          ) : <span>🎓 All done!</span>}
        </div>
      </header>

      {lics.length > 0 && (
        <div className="path-lics" title="Earned by flying the 🗺 world map in 🎮 Play. Each licence matches a stage below.">
          <span className="muted small">🪪 Licences from 🎮 Play:</span>
          {lics.map((l) => (
            <span key={l.id} className={`lic-chip play-small ${l.earned ? 'earned' : ''}`}>
              {l.earned ? l.icon : '🔒'} {l.title} → stage {l.stage.number} {l.stage.icon}
            </span>
          ))}
        </div>
      )}

      {stages.map((st, i) => {
        const c = core(st);
        const n = c.filter((s) => done.has(s.lesson)).length;
        return (
          <section key={st.id} className={`path-stage ${n === c.length ? 'complete' : ''}`}>
            <button className="path-stage-head" onClick={() => setOpen({ ...open, [st.id]: !isOpen(st.id) })}>
              <span className="path-stage-icon">{st.icon}</span>
              <span className="path-stage-title">
                <b>{i + 1} · {st.title}</b>
                <span className="muted">You'll be able to {st.goal}.</span>
              </span>
              <span className="path-stage-count">{n === c.length ? '✔ ' : ''}{n} / {c.length}</span>
              <span className="path-chevron">{isOpen(st.id) ? '▴' : '▾'}</span>
            </button>
            {isOpen(st.id) && <ol className="path-steps">{st.steps.map(step)}</ol>}
          </section>
        );
      })}
    </div>
  );
}
