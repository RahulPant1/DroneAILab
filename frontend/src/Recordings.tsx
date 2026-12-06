// 🎬 Your flight videos: play them (with the HUD, or clean), download the MP4 / the DJI-style telemetry .SRT, make a
// GIF or a timelapse, delete. Also the ⏺ Rec button that sits in the 3D view's corner.

import { useEffect, useState } from 'react';
import { MAX_SECONDS, options, startRecording, stopRecording, useRecorder } from './recorder';

interface Rec {
  id: string;
  title: string;
  scene: string;
  created: string;
  status: 'uploading' | 'processing' | 'working' | 'ready' | 'error';
  error: string | null;
  duration_s: number | null;
  width: number | null;
  height: number | null;
  files: string[];
  timelapse_speed?: number;
}

const url = (r: Rec, f: string, download = false) => `/api/recordings/${r.id}/file/${f}${download ? '?download=true' : ''}`;
const mmss = (s: number) => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`;

export function RecordButton() {
  const r = useRecorder();
  const [err, setErr] = useState('');
  const [sensors, setSensors] = useState(options.sensors);
  return (
    <>
      {r.phase === 'recording' ? (
        <button className="rec-btn on" onClick={stopRecording} title="Stop and save">⏹ {mmss(r.seconds)} / {mmss(MAX_SECONDS)}</button>
      ) : (
        <button className="rec-btn" disabled={r.phase === 'uploading'} title="Record the 3D view as a video (with a telemetry HUD, like real drone footage)"
          onClick={() => setErr(startRecording() ?? '')}>
          {r.phase === 'uploading' ? '⏳ Saving…' : '⏺ Rec'}
        </button>
      )}
      {r.phase === 'idle' && (
        <label className="rec-opt" title="Also put the sensor views you have open (flow camera, down camera, minimap) into the video, small, on the right">
          <input type="checkbox" checked={sensors} onChange={(e) => { options.sensors = e.target.checked; setSensors(e.target.checked); }} /> 📡 with sensors
        </label>
      )}
      {(err || r.message) && <span className="scene-attrib">{err || r.message}</span>}
    </>
  );
}

function Player({ r }: { r: Rec }) {
  const options = (['hud.mp4', 'clean.mp4', 'timelapse.mp4'] as const).filter((f) => r.files.includes(f));
  const [which, setWhich] = useState<string>(options[0] ?? 'clean.mp4');
  const make = (kind: string, speed?: number) =>
    fetch(`/api/recordings/${r.id}/make`, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ kind, speed }) });
  return (
    <div className="rec-player">
      <video key={which} src={url(r, which)} controls preload="metadata" />
      <div className="row small">
        {options.map((f) => (
          <button key={f} className={`play-small ${which === f ? 'on' : ''}`} onClick={() => setWhich(f)}>
            {f === 'hud.mp4' ? '📟 With HUD' : f === 'clean.mp4' ? '🎥 Clean' : `⏩ Timelapse ×${r.timelapse_speed ?? ''}`}
          </button>
        ))}
        <span className="spacer" />
        <a className="play-small" href={url(r, which, true)}>⬇ MP4</a>
        {r.files.includes('telemetry.srt') && (
          <a className="play-small" href={url(r, 'telemetry.srt', true)}
            title="The telemetry as subtitles, like the .SRT file a DJI drone saves with every video. Load it in VLC next to the clean video.">⬇ .SRT</a>
        )}
        {r.files.includes('preview.gif') ? <a className="play-small" href={url(r, 'preview.gif', true)}>⬇ GIF</a>
          : <button className="play-small" disabled={r.status !== 'ready'} onClick={() => make('gif')} title="The first 12 seconds as a small GIF (for a chat message)">🎞 Make GIF</button>}
        <select className="play-small" disabled={r.status !== 'ready'} value="" onChange={(e) => e.target.value && make('timelapse', Number(e.target.value))}>
          <option value="">⏩ Timelapse…</option>
          {[2, 4, 8, 16].map((k) => <option key={k} value={k}>×{k} faster</option>)}
        </select>
      </div>
    </div>
  );
}

export default function Recordings({ onClose }: { onClose?: () => void }) {
  const [recs, setRecs] = useState<Rec[] | null>(null);
  const [open, setOpen] = useState<string | null>(null);
  const [msg, setMsg] = useState('');
  const recorder = useRecorder();
  useEffect(() => {
    let alive = true;
    const load = () => fetch('/api/recordings').then((r) => r.json()).then((x: Rec[]) => { if (alive) setRecs(x); }).catch(() => setMsg('Couldn’t load the videos.'));
    load();
    const id = window.setInterval(load, 2000); // processing finishes in the background
    return () => { alive = false; window.clearInterval(id); };
  }, [recorder.lastId]);
  useEffect(() => {
    if (open === null && recs && recs.length && recs[0].status === 'ready' && recs[0].id === recorder.lastId) setOpen(recs[0].id);
  }, [recs, open, recorder.lastId]);
  const del = async (r: Rec) => {
    if (!window.confirm(`Delete “${r.title}” (${r.created})?`)) return;
    await fetch(`/api/recordings/${r.id}`, { method: 'DELETE' });
    setRecs((xs) => (xs ?? []).filter((x) => x.id !== r.id));
  };
  return (
    <section className="card recordings">
      <div className="row">
        <h3>🎬 Your flight videos</h3>
        <span className="spacer" />
        {onClose && <button className="link" onClick={onClose}>close</button>}
      </div>
      <p className="small muted">
        Press <b>⏺ Rec</b> in the corner of the 3D view, fly, press it again. You get the video, the same video with a
        telemetry HUD burned in, and a <b>.SRT</b> file like the one real DJI drones record next to every video. Made with
        ffmpeg on this laptop; kept in <code>data/recordings/</code> (the newest 30).
      </p>
      {msg && <p className="small">{msg}</p>}
      {recs && recs.length === 0 && <p className="muted">No videos yet.</p>}
      <div className="rec-list">
        {(recs ?? []).map((r) => (
          <div key={r.id} className={`rec-item ${open === r.id ? 'open' : ''}`}>
            <div className="rec-head" onClick={() => setOpen(open === r.id ? null : r.id)}>
              {r.files.includes('thumb.jpg') ? <img src={url(r, 'thumb.jpg')} alt="" /> : <div className="rec-thumb-empty">🎬</div>}
              <div>
                <b>{r.title}</b>
                <div className="small muted">{r.created}{r.duration_s ? ` · ${mmss(r.duration_s)}` : ''}{r.width ? ` · ${r.width}×${r.height}` : ''}</div>
                <div className="small">
                  {r.status === 'ready' ? '✅ ready' : r.status === 'error' ? <span className="flow-bad">⚠ {r.error}</span> : `⏳ ${r.status}…`}
                  {r.status === 'ready' && r.error && <span className="flow-bad"> · {r.error}</span>}
                </div>
              </div>
              <span className="spacer" />
              <button className="link" onClick={(e) => { e.stopPropagation(); void del(r); }} title="Delete">🗑</button>
            </div>
            {open === r.id && (r.status === 'ready' || r.status === 'working') && <Player r={r} />}
          </div>
        ))}
      </div>
    </section>
  );
}
