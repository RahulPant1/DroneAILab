// 🧭 The learning path (GET /api/learn-path) and which lessons you've ticked as done (saved in this browser).

import { useEffect, useState } from 'react';

export interface PathLab { id: string; number: number; title: string }
export interface PathStep { lesson: string; title: string; try: string; extra: boolean; labs: PathLab[] }
export interface PathStage { id: string; icon: string; title: string; goal: string; steps: PathStep[] }

let cached: Promise<PathStage[]> | null = null;

/** The six stages, fetched once. */
export function loadPath(): Promise<PathStage[]> {
  cached ??= fetch('/api/learn-path')
    .then((r) => (r.ok ? r.json() : Promise.reject(new Error(`HTTP ${r.status}`))))
    .then((d: { stages: PathStage[] }) => d.stages)
    .catch((e) => { cached = null; throw e; });
  return cached;
}

export function usePath(): PathStage[] | null {
  const [stages, setStages] = useState<PathStage[] | null>(null);
  useEffect(() => { loadPath().then(setStages).catch(() => setStages([])); }, []);
  return stages;
}

// ---- ✔ progress: the lessons whose self-check you can answer ----

const KEY = 'dronelab.learn.done';
const listeners = new Set<() => void>();

function read(): Set<string> {
  try {
    return new Set(JSON.parse(localStorage.getItem(KEY) ?? '[]') as string[]);
  } catch {
    return new Set();
  }
}

export function setDone(lesson: string, done: boolean): void {
  const s = read();
  if (done) s.add(lesson); else s.delete(lesson);
  try { localStorage.setItem(KEY, JSON.stringify([...s])); } catch { /* storage unavailable */ }
  listeners.forEach((f) => f());
}

export function useDone(): Set<string> {
  const [done, setDoneState] = useState(read);
  useEffect(() => {
    const f = () => setDoneState(read());
    listeners.add(f);
    return () => { listeners.delete(f); };
  }, []);
  return done;
}
