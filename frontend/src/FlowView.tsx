// 👁 The flow camera's picture (64 × 64, looking straight down, top = the drone's nose), with the movement it measured
// and whether it can see anything to track. Drawn over the 3D view while camera navigation is on.

import { useEffect, useRef, useState } from 'react';
import { sim, type FlowStatus } from './sim';

const SCALE = 2.5;

export default function FlowView() {
  const canvas = useRef<HTMLCanvasElement>(null);
  const [f, setF] = useState<FlowStatus | null>(null);
  const img = useRef<{ image: string; w: number; h: number } | null>(null);
  useEffect(() => {
    let shown = '';
    return sim.subscribeState(() => {
      const fl = sim.latest?.flow ?? null;
      if (fl?.image && fl.w && fl.h) img.current = { image: fl.image, w: fl.w, h: fl.h };
      const lp = sim.latest?.loop;
      const key = fl ? `${fl.ok}${fl.quality}${fl.image ? 1 : 0}${fl.height_source}${lp?.places}${lp?.closures}` : '';
      if (key !== shown) {
        shown = key;
        setF(fl);
      }
    });
  }, []);

  useEffect(() => {
    const el = canvas.current, pic = img.current, s = sim.latest;
    if (!el || !pic || !f || !s) return;
    const ctx = el.getContext('2d');
    if (!ctx) return;
    const bytes = atob(pic.image);
    const data = ctx.createImageData(pic.w, pic.h);
    for (let i = 0; i < bytes.length; i++) {
      const v = bytes.charCodeAt(i);
      data.data.set([v, v, v, 255], 4 * i);
    }
    // draw at SCALE with sharp pixels, then the measured movement on top (in the drone's frame: up = forward)
    const tmp = document.createElement('canvas');
    tmp.width = pic.w;
    tmp.height = pic.h;
    tmp.getContext('2d')!.putImageData(data, 0, 0);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(tmp, 0, 0, el.width, el.height);
    const yaw = s.euler_rad[2];
    const [vx, vy] = f.vel_m_s;
    const fwd = vx * Math.cos(yaw) + vy * Math.sin(yaw), left = -vx * Math.sin(yaw) + vy * Math.cos(yaw);
    const k = 14, cx = el.width / 2, cy = el.height / 2;
    const ex = cx - left * k, ey = cy - fwd * k;
    ctx.strokeStyle = f.ok ? '#ffd166' : '#ef476f';
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(ex, ey);
    ctx.stroke();
    ctx.beginPath();
    ctx.arc(ex, ey, 3.5, 0, Math.PI * 2);
    ctx.fillStyle = ctx.strokeStyle;
    ctx.fill();
  }, [f]);

  if (!f) return null;
  const lp = sim.latest?.loop ?? null;
  const w = (img.current?.w ?? 64) * SCALE, h = (img.current?.h ?? 64) * SCALE;
  return (
    <div className="flow-view" title="What the downward flow camera sees (64 × 64 pixels, 42° wide; top = the drone's nose). It measures how far the picture slides between two frames, 20 times a second. Yellow arrow = how it thinks the drone is moving.">
      <canvas ref={canvas} width={w} height={h} />
      <div className="small">
        👁 {f.method === 'flow' ? 'optical flow' : 'keyframe VO'} ·{' '}
        {f.ok ? <b className="flow-ok">✅ tracking</b> : <b className="flow-bad">❌ can't see the ground</b>}
      </div>
      {lp && (
        <div className="small" title="Every 1.5 m it keeps a little north-up map tile of the ground. When it's back somewhere it has been, it matches the view with the tile and corrects its drift.">
          🔁 remembers {lp.places} places · {lp.closures} loops closed{lp.last_fix_m !== null && lp.closures > 0 ? ` · last fix ${lp.last_fix_m.toFixed(2)} m` : ''}
        </div>
      )}
      <div className="small muted">
        quality {f.quality.toFixed(0)} (needs {f.quality_min}){f.gain && f.gain > 1.5 ? ` · gain ×${f.gain.toFixed(0)} (dark: noisy)` : ''} · height {f.range_m?.toFixed(1) ?? '–'} m ({f.height_source === 'baro' ? 'barometer: too high for the rangefinder' : 'rangefinder'})
      </div>
    </div>
  );
}
