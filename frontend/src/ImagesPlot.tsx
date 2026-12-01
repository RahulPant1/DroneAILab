// Pictures from a run: a strip of frames (camera pictures, depth maps, height maps...), or, for a film (extra.video),
// a player. Any set of frames can be saved as a video (🎞): the browser draws each frame exactly as shown here, and
// ffmpeg on the server joins them (backend/media/frames.py); the video appears in 🎬 Videos.

import { useEffect, useRef, useState } from 'react';
import type { ImagesExtra, PlotDef } from './lab';
import { drawNdvi, PALETTES } from './ndvi';

type Frame = ImagesExtra['frames'][number];

// 'classes' (a map being built): 0 unknown, 1 free, 2 wall, 3 the path flown, 4 the drone
const CLASSES: [number, number, number][] = [[24, 28, 40], [200, 208, 220], [230, 70, 90], [76, 201, 240], [255, 209, 102]];

/** Draw one frame into a canvas context at its own size (w x h pixels). */
export function drawFrame(ctx: CanvasRenderingContext2D, f: Frame): void {
  if (f.colormap === 'ndvi') {
    drawNdvi(ctx, f.image, f.w, f.h, f.marks ?? []);
    return;
  }
  const bytes = atob(f.image);
  const img = ctx.createImageData(f.w, f.h);
  if (f.colormap === 'rgb') {
    for (let i = 0, j = 0; i < f.w * f.h; i++, j += 3) img.data.set([bytes.charCodeAt(j), bytes.charCodeAt(j + 1), bytes.charCodeAt(j + 2), 255], 4 * i);
  } else if (f.colormap === 'classes') {
    for (let i = 0; i < bytes.length; i++) img.data.set([...(CLASSES[bytes.charCodeAt(i)] ?? CLASSES[0]), 255], 4 * i);
  } else if (f.colormap) {
    const pal = PALETTES[f.colormap];
    for (let i = 0; i < bytes.length; i++) {
      const b = bytes.charCodeAt(i);
      const [r, g, bl] = b === 0 ? [8, 10, 16] : pal(f.colormap === 'diff' ? b / 255 : (b - 1) / 254);
      img.data.set([r, g, bl, 255], 4 * i);
    }
  } else {
    for (let i = 0; i < bytes.length; i++) {
      const v = bytes.charCodeAt(i);
      img.data.set([v * 0.85, v, v * 0.8, 255], 4 * i);
    }
  }
  ctx.putImageData(img, 0, 0);
  if (f.detection) {
    const b = f.detection.box;
    ctx.strokeStyle = '#ef476f';
    ctx.strokeRect(b[0] - 1, b[1] - 1, b[2] - b[0] + 3, b[3] - b[1] + 3);
  }
}

const caption = (f: Frame) => f.caption ?? `${(f.alt_m ?? 0).toFixed(1)} m up · ${f.detection ? `marker: ${f.detection.pixels} px` : 'no marker'}`;
const smooth = (f: Frame) => f.colormap === 'rgb' || f.colormap === 'depth' || f.colormap === 'ndvi';

function displaySize(f: Frame): { width: number; height: number } {
  const k = f.colormap === 'ndvi' ? Math.min(2.4, 440 / Math.max(f.w, f.h))
    : f.colormap ? Math.min(4, 300 / Math.max(f.w, f.h)) : Math.min(4, 220 / Math.max(f.w, f.h));
  return { width: f.w * k, height: f.h * k };
}

function Picture({ f }: { f: Frame }) {
  const ref = useRef<HTMLCanvasElement>(null);
  useEffect(() => {
    const ctx = ref.current?.getContext('2d');
    if (ctx) drawFrame(ctx, f);
  }, [f]);
  return (
    <figure className="cam-frame">
      <canvas ref={ref} width={f.w} height={f.h} style={{ ...displaySize(f), imageRendering: smooth(f) ? 'auto' : 'pixelated' }} />
      <figcaption className="small">{caption(f)}</figcaption>
    </figure>
  );
}

/** Render frames to JPEGs at a common size (with the caption underneath) and ask the server for a video. */
async function saveVideo(frames: Frame[], fps: number, title: string): Promise<string> {
  const f0 = frames[0];
  const k = Math.max(1, Math.round(640 / Math.max(f0.w, f0.h)));
  const W = f0.w * k, band = 30, H = f0.h * k + band;
  const out = document.createElement('canvas');
  out.width = W + (W % 2);
  out.height = H + (H % 2);
  const g = out.getContext('2d')!;
  const tmp = document.createElement('canvas');
  const jpegs: string[] = [];
  for (const f of frames) {
    tmp.width = f.w;
    tmp.height = f.h;
    drawFrame(tmp.getContext('2d')!, f);
    g.fillStyle = '#0b1020';
    g.fillRect(0, 0, out.width, out.height);
    g.imageSmoothingEnabled = smooth(f);
    g.drawImage(tmp, 0, 0, f.w * k, f.h * k);
    g.fillStyle = '#e8ecf4';
    g.font = '16px system-ui, sans-serif';
    g.fillText(caption(f), 10, f.h * k + 21);
    jpegs.push(out.toDataURL('image/jpeg', 0.9));
  }
  const r = await fetch('/api/media/frames', {
    method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ title, fps, frames: jpegs, scene: 'Lab' }),
  });
  const body = await r.json();
  if (!r.ok) throw new Error(body.detail ?? `HTTP ${r.status}`);
  return body.id as string;
}

function SaveVideo({ frames, fps, title }: { frames: Frame[]; fps: number; title: string }) {
  const [msg, setMsg] = useState('');
  const [busy, setBusy] = useState(false);
  return (
    <span className="small">
      <button className="link" disabled={busy} title="Make an MP4 of these pictures (it appears in 🎬 Videos)"
        onClick={async () => {
          setBusy(true);
          setMsg('Making the video…');
          try {
            await saveVideo(frames, fps, title);
            setMsg('🎬 Saved: see the 🎬 Videos tab.');
          } catch (e) {
            setMsg(`Couldn't make it: ${(e as Error).message}`);
          } finally {
            setBusy(false);
          }
        }}>🎞 Save as video</button>{' '}
      <span className="muted">{msg}</span>
    </span>
  );
}

function Player({ frames, fps }: { frames: Frame[]; fps: number }) {
  const ref = useRef<HTMLCanvasElement>(null);
  const [i, setI] = useState(0);
  const [playing, setPlaying] = useState(false);
  const f = frames[Math.min(i, frames.length - 1)];
  useEffect(() => {
    const ctx = ref.current?.getContext('2d');
    if (ctx) drawFrame(ctx, f);
  }, [f]);
  useEffect(() => {
    if (!playing) return;
    const id = window.setInterval(() => setI((k) => (k + 1 >= frames.length ? 0 : k + 1)), 1000 / fps);
    return () => window.clearInterval(id);
  }, [playing, fps, frames.length]);
  const size = displaySize(f);
  const k = Math.max(1, 360 / Math.max(size.width, size.height));
  return (
    <div className="film">
      <canvas ref={ref} width={f.w} height={f.h} style={{ width: size.width * k, height: size.height * k, imageRendering: smooth(f) ? 'auto' : 'pixelated' }} />
      <div className="row small">
        <button className="play-small" onClick={() => setPlaying(!playing)}>{playing ? '⏸' : '▶'}</button>
        <input type="range" min={0} max={frames.length - 1} value={i} onChange={(e) => { setPlaying(false); setI(Number(e.target.value)); }} />
        <span className="muted">{i + 1} / {frames.length}</span>
      </div>
      <div className="small">{caption(f)}</div>
    </div>
  );
}

export default function ImagesPlot({ plot }: { plot: PlotDef }) {
  const extra = plot.extra as unknown as (ImagesExtra & { video?: boolean; fps?: number }) | undefined;
  const frames = extra?.frames ?? [];
  const video = !!extra?.video && frames.length > 1;
  const fps = extra?.fps ?? (video ? 4 : 1);
  return (
    <figure className={video || frames.length > 2 || frames.some((f) => f.colormap === 'rgb') ? 'chart images-wide' : 'chart'}>
      <figcaption>
        <b>{plot.title}</b>
        <span className="how">{plot.how_to_read}</span>
      </figcaption>
      {video ? <Player frames={frames} fps={fps} />
        : <div className="cam-strip">{frames.length ? frames.map((f, i) => <Picture key={i} f={f} />) : <span className="muted small">No pictures.</span>}</div>}
      {frames.length > 1 && <SaveVideo frames={frames} fps={fps} title={plot.title} />}
    </figure>
  );
}
