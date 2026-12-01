// 📷 Depth of your own photo: the picture is shrunk in the browser and sent as raw RGB pixels; the server runs
// Depth Anything V2 small on the CPU and sends back a relative depth picture (no metres: we don't know your camera).

import { useEffect, useRef, useState } from 'react';
import { PALETTES } from './ndvi';

const MAX_SIDE = 518;

interface Depth { w: number; h: number; image: string; seconds: number }

export default function PhotoDepth() {
  const photoRef = useRef<HTMLCanvasElement>(null);
  const depthRef = useRef<HTMLCanvasElement>(null);
  const [size, setSize] = useState<[number, number] | null>(null);
  const [depth, setDepth] = useState<Depth | null>(null);
  const [busy, setBusy] = useState(false);
  const [msg, setMsg] = useState('');

  async function pick(file: File | undefined) {
    if (!file) return;
    setDepth(null);
    setMsg('');
    const bmp = await createImageBitmap(file).catch(() => null);
    if (!bmp) {
      setMsg("That file isn't a picture the browser can open.");
      return;
    }
    const s = Math.min(1, MAX_SIDE / Math.max(bmp.width, bmp.height));
    const w = Math.max(16, Math.round(bmp.width * s)), h = Math.max(16, Math.round(bmp.height * s));
    const c = photoRef.current;
    if (!c) return;
    c.width = w;
    c.height = h;
    const ctx = c.getContext('2d');
    if (!ctx) return;
    ctx.drawImage(bmp, 0, 0, w, h);
    setSize([w, h]);
    const rgba = ctx.getImageData(0, 0, w, h).data;
    const rgb = new Uint8Array(w * h * 3);
    for (let i = 0, j = 0; i < rgba.length; i += 4, j += 3) rgb.set([rgba[i], rgba[i + 1], rgba[i + 2]], j);
    setBusy(true);
    try {
      const resp = await fetch(`/api/vision/depth?w=${w}&h=${h}`, { method: 'POST', body: rgb });
      const body = await resp.json();
      if (!resp.ok) throw new Error(body.detail ?? `HTTP ${resp.status}`);
      setDepth(body as Depth);
    } catch (e) {
      setMsg(String((e as Error).message ?? e));
    } finally {
      setBusy(false);
    }
  }

  useEffect(() => {
    const c = depthRef.current;
    if (!c || !depth) return;
    c.width = depth.w;
    c.height = depth.h;
    const ctx = c.getContext('2d');
    if (!ctx) return;
    const bytes = atob(depth.image);
    const img = ctx.createImageData(depth.w, depth.h);
    for (let i = 0; i < bytes.length; i++) {
      const [r, g, b] = PALETTES.depth((bytes.charCodeAt(i) - 1) / 254);
      img.data.set([r, g, b, 255], 4 * i);
    }
    ctx.putImageData(img, 0, 0);
  }, [depth]);

  const style = size ? { width: Math.min(320, size[0]), height: (Math.min(320, size[0]) * size[1]) / size[0] } : { display: 'none' };
  return (
    <section className="card photo-depth">
      <h3>📷 Try it on your own photo</h3>
      <p className="small muted">
        Pick a photo (it stays on this laptop). The same AI model guesses its depth: yellow = near, blue = far. With no
        height or tilt to go on, it can only say <i>nearer</i> or <i>farther</i>, not how many metres.
      </p>
      <input type="file" accept="image/*" disabled={busy} onChange={(e) => pick(e.target.files?.[0])} />
      <div className="row photo-depth-pics">
        <canvas ref={photoRef} style={style} />
        <canvas ref={depthRef} style={depth ? style : { display: 'none' }} />
      </div>
      <p className="small muted">{busy ? 'Thinking… (the first one also loads the model, ~1 s)' : depth ? `Took ${depth.seconds} s on the CPU.` : msg}</p>
    </section>
  );
}
