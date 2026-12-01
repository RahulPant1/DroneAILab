"""🎬 Flight recordings: the browser records the 3D view (a WebM video) and, 10 times a second, the telemetry. Here
ffmpeg turns that into:

  clean.mp4      the flight, as an ordinary MP4 anyone can play
  telemetry.srt  the telemetry as a subtitle track, like the .SRT file a DJI drone records next to every video
                 (height, speed, heading, battery... one entry per sample); any player can show it
  hud.mp4        the same flight with a HUD burned in (telemetry bar, scene, events like "Delivered!"), drawn with
                 ffmpeg's subtitle renderer (libass) from an .ASS file we write
  thumb.jpg      a still for the gallery
  preview.gif    on request: the first seconds as a small GIF
  timelapse.mp4  on request: the flight N times faster

Everything lives in data/recordings/<id>/ (not in git: it's your own flying). Encoding runs in a background thread,
one ffmpeg at a time, with few threads, so the live view stays smooth.
"""

from __future__ import annotations

import json
import re
import shutil
import threading
import time
import uuid
from pathlib import Path

from . import ffmpeg

REC_DIR = Path(__file__).resolve().parents[2] / "data" / "recordings"
MAX_UPLOAD_BYTES = 300 * 2**20
MAX_RECORDINGS = 30  # the oldest are deleted beyond this (disk space on C: is tight)
FPS = 30
FILES = ("raw.webm", "clean.mp4", "hud.mp4", "telemetry.srt", "hud.ass", "thumb.jpg", "preview.gif", "timelapse.mp4")
GIF_SECONDS = 12.0
EVENT_SHOW_S = 3.5
_ID = re.compile(r"rec-\d{8}-\d{6}-[0-9a-f]{6}")


def _dir(rec_id: str) -> Path:
    if not _ID.fullmatch(rec_id):
        raise ValueError("Bad recording id.")
    return REC_DIR / rec_id


def _meta_path(rec_id: str) -> Path:
    return _dir(rec_id) / "meta.json"


def read_meta(rec_id: str) -> dict:
    try:
        return json.loads(_meta_path(rec_id).read_text())
    except (OSError, ValueError):
        raise ValueError("No such recording.") from None


def _write_meta(rec_id: str, meta: dict) -> None:
    tmp = _meta_path(rec_id).with_suffix(".tmp")
    tmp.write_text(json.dumps(meta, indent=1))
    tmp.replace(_meta_path(rec_id))


def _update(rec_id: str, **changes) -> dict:
    meta = read_meta(rec_id)
    meta.update(changes)
    meta["files"] = [f for f in FILES if (_dir(rec_id) / f).is_file()]
    _write_meta(rec_id, meta)
    return meta


def new_recording(title: str, scene: str) -> tuple[str, Path]:
    """Make a folder for an upload; returns (id, where to write the raw WebM)."""
    rec_id = time.strftime("rec-%Y%m%d-%H%M%S-") + uuid.uuid4().hex[:6]
    d = _dir(rec_id)
    d.mkdir(parents=True)
    tidy = lambda t, n: re.sub(r"[\x00-\x1f]", " ", str(t)).strip()[:n]  # noqa: E731  (emoji are fine in the gallery)
    _write_meta(rec_id, {"id": rec_id, "title": tidy(title, 80) or "Flight", "scene": tidy(scene, 60),
                         "created": time.strftime("%Y-%m-%d %H:%M:%S"), "status": "uploading", "error": None,
                         "duration_s": None, "width": None, "height": None, "files": []})
    return rec_id, d / "raw.webm"


def list_recordings() -> list[dict]:
    if not REC_DIR.is_dir():
        return []
    out = []
    for d in sorted(REC_DIR.iterdir(), reverse=True):
        if d.is_dir() and _ID.fullmatch(d.name):
            try:
                out.append(read_meta(d.name))
            except ValueError:
                continue
    return out


def delete(rec_id: str) -> None:
    d = _dir(rec_id)
    if d.is_dir():
        shutil.rmtree(d)


def file_path(rec_id: str, name: str) -> Path:
    if name not in FILES:
        raise ValueError("Bad file name.")
    f = _dir(rec_id) / name
    if not f.is_file():
        raise ValueError("Not made (yet).")
    return f


def _prune() -> None:
    recs = list_recordings()
    for m in recs[MAX_RECORDINGS:]:
        delete(m["id"])


# ---- the telemetry as subtitles: DJI-style .SRT, and an .ASS HUD ----

def _clean(text: str) -> str:
    """Plain text for the HUD font: no emoji (the font hasn't got them), no ASS control characters."""
    t = "".join(ch for ch in str(text) if ord(ch) < 0x2190 or 0x2190 <= ord(ch) <= 0x21FF)
    return re.sub(r"[{}\\\n\r]", " ", t).strip()


def _ts_srt(t: float) -> str:
    ms = int(round(max(t, 0.0) * 1000))
    return f"{ms // 3600000:02d}:{ms // 60000 % 60:02d}:{ms // 1000 % 60:02d},{ms % 1000:03d}"


def _ts_ass(t: float) -> str:
    cs = int(round(max(t, 0.0) * 100))
    return f"{cs // 360000:d}:{cs // 6000 % 60:02d}:{cs // 100 % 60:02d}.{cs % 100:02d}"


def _num(v, fmt: str, missing: str = "--") -> str:
    try:
        return format(float(v), fmt)
    except (TypeError, ValueError):
        return missing


def write_srt(samples: list[dict], path: Path) -> None:
    """One subtitle per sample, the way a DJI drone's .SRT looks (with local x/y in metres instead of GPS)."""
    lines = []
    for k, (a, b) in enumerate(zip(samples, samples[1:] + [None]), start=1):
        t0 = float(a["t"])
        t1 = float(b["t"]) if b else t0 + 0.1
        dt_ms = int(round((t1 - t0) * 1000))
        lines += [str(k), f"{_ts_srt(t0)} --> {_ts_srt(t1)}",
                  f'<font size="28">FrameCnt: {k}, DiffTime: {dt_ms}ms',
                  f"[x: {_num(a.get('x'), '.2f')}] [y: {_num(a.get('y'), '.2f')}] [rel_alt: {_num(a.get('alt'), '.2f')}] "
                  f"[speed: {_num(a.get('spd'), '.2f')}] [heading: {_num(a.get('hdg'), '.0f')}] "
                  f"[battery: {_num(a.get('bat'), '.0f')}]</font>", ""]
    path.write_text("\n".join(lines))


def write_ass(samples: list[dict], events: list[dict], width: int, height: int, title: str, path: Path) -> None:
    """The HUD: a telemetry bar at the bottom, the scene and what's happening at the top left, a REC clock at the top
    right, and big event messages ("Delivered!") in the middle for a few seconds."""
    fs = max(14, round(height * 0.032))
    big = round(fs * 1.5)
    pad = max(4, fs // 3)
    head = f"""[Script Info]
ScriptType: v4.00+
PlayResX: {width}
PlayResY: {height}
WrapStyle: 0
ScaledBorderAndShadow: yes

[V4+ Styles]
Format: Name, Fontname, Fontsize, PrimaryColour, SecondaryColour, OutlineColour, BackColour, Bold, Italic, Underline, StrikeOut, ScaleX, ScaleY, Spacing, Angle, BorderStyle, Outline, Shadow, Alignment, MarginL, MarginR, MarginV, Encoding
Style: Bar,DejaVu Sans Mono,{fs},&H00FFFFFF,&H00FFFFFF,&H50181410,&H50181410,1,0,0,0,100,100,0,0,3,{pad},0,2,{pad * 2},{pad * 2},{pad * 2},1
Style: Title,DejaVu Sans,{fs},&H00FFFFFF,&H00FFFFFF,&H50181410,&H50181410,1,0,0,0,100,100,0,0,3,{pad},0,7,{pad * 2},{pad * 2},{pad * 2},1
Style: Rec,DejaVu Sans Mono,{fs},&H004747EF,&H004747EF,&H50181410,&H50181410,1,0,0,0,100,100,0,0,3,{pad},0,9,{pad * 2},{pad * 2},{pad * 2},1
Style: Event,DejaVu Sans,{big},&H0066D1FF,&H0066D1FF,&H00000000,&H64000000,1,0,0,0,100,100,0,0,1,{max(2, pad // 2)},2,8,{pad * 4},{pad * 4},{round(height * 0.16)},1

[Events]
Format: Layer, Start, End, Style, Name, MarginL, MarginR, MarginV, Effect, Text
"""
    rows = []
    for a, b in zip(samples, samples[1:] + [None]):
        t0 = float(a["t"])
        t1 = float(b["t"]) if b else t0 + 0.5
        s, e = _ts_ass(t0), _ts_ass(t1)
        bat = f"   BAT {_num(a.get('bat'), '3.0f')} %" if a.get("bat") is not None else ""
        rows.append(f"Dialogue: 0,{s},{e},Bar,,0,0,0,,ALT {_num(a.get('alt'), '5.1f')} m   "
                    f"SPD {_num(a.get('spd'), '4.1f')} m/s   HDG {_num(a.get('hdg'), '03.0f')}{bat}")
        parts = []
        for x in (_clean(title), _clean(a.get("scene", "")), _clean(a.get("mode", ""))):
            if x and x not in parts:
                parts.append(x)
        top = " · ".join(parts)
        extra = _clean(a.get("info", ""))
        rows.append(f"Dialogue: 0,{s},{e},Title,,0,0,0,,{top}" + (f"\\N{extra}" if extra else ""))
        rows.append(f"Dialogue: 0,{s},{e},Rec,,0,0,0,,REC  {_ts_ass(t0)[:-3]}")
    for ev in events:
        t = float(ev.get("t", 0.0))
        text = _clean(ev.get("text", ""))
        m = re.match(r"(.{12,80}?[.!?])(\s|$)", text)  # the first sentence is enough on screen
        text = m.group(1) if m else text[:80]
        if text:
            rows.append(f"Dialogue: 1,{_ts_ass(t)},{_ts_ass(t + EVENT_SHOW_S)},Event,,0,0,0,,{{\\fad(200,400)}}{text}")
    path.write_text(head + "\n".join(rows) + "\n", encoding="utf-8")


# ---- making the videos ----

def _clean_samples(samples) -> list[dict]:
    out = []
    for s in samples if isinstance(samples, list) else []:
        if isinstance(s, dict) and isinstance(s.get("t"), (int, float)):
            out.append(s)
    out.sort(key=lambda s: s["t"])
    return out[:20000]


def process(rec_id: str, samples, events) -> None:
    """Start making the videos in the background (status in meta.json: processing -> ready | error)."""
    samples, events = _clean_samples(samples), [e for e in (events or []) if isinstance(e, dict)][:500]
    d = _dir(rec_id)
    (d / "telemetry.json").write_text(json.dumps({"samples": samples, "events": events}))
    _update(rec_id, status="processing", error=None)
    threading.Thread(target=_process, args=(rec_id, samples, events), daemon=True).start()


def _process(rec_id: str, samples: list[dict], events: list[dict]) -> None:
    d = _dir(rec_id)
    raw = d / "raw.webm"
    try:
        # 1. the clean MP4 at a steady frame rate (browser recordings have uneven timestamps)
        ffmpeg.run(["-i", str(raw), "-vf", f"fps={FPS},{ffmpeg.EVEN}", "-an", *ffmpeg.ENCODE, str(d / "clean.mp4")])
        info = ffmpeg.probe(d / "clean.mp4")
        _update(rec_id, width=info["width"], height=info["height"], duration_s=info["duration_s"])
        # 2. a still for the gallery
        at = min(1.0, (info["duration_s"] or 2.0) / 2)
        ffmpeg.run(["-ss", f"{at:.2f}", "-i", str(d / "clean.mp4"), "-frames:v", "1", "-vf", "scale=320:-2", str(d / "thumb.jpg")])
        # 3. telemetry: the DJI-style subtitle file, and the HUD burned in
        if samples:
            write_srt(samples, d / "telemetry.srt")
            write_ass(samples, events, info["width"], info["height"], read_meta(rec_id)["title"], d / "hud.ass")
            ffmpeg.run(["-i", str(d / "clean.mp4"), "-vf", f"ass={_escape(d / 'hud.ass')}", *ffmpeg.ENCODE, str(d / "hud.mp4")])
        raw.unlink(missing_ok=True)  # the MP4 has it all now (and it's much smaller)
        _update(rec_id, status="ready")
    except (ffmpeg.FFmpegError, OSError, ValueError) as exc:
        _update(rec_id, status="error", error=str(exc))
    _prune()


def _escape(p: Path) -> str:
    """A path inside an ffmpeg filter argument: escape the characters the filter syntax uses."""
    return str(p).replace("\\", "\\\\").replace(":", "\\:").replace("'", "\\'").replace(",", "\\,")


def make_extra(rec_id: str, kind: str, speed: int = 4) -> None:
    """On request: 'gif' (the first seconds, small) or 'timelapse' (N times faster)."""
    meta = read_meta(rec_id)
    if meta["status"] != "ready":
        raise ValueError("The recording isn't ready yet.")
    if kind not in ("gif", "timelapse"):
        raise ValueError("Make a gif or a timelapse.")
    if kind == "timelapse" and speed not in (2, 4, 8, 16):
        raise ValueError("Timelapse speed: 2, 4, 8 or 16.")
    _update(rec_id, status="working")
    threading.Thread(target=_extra, args=(rec_id, kind, speed), daemon=True).start()


def _extra(rec_id: str, kind: str, speed: int) -> None:
    d = _dir(rec_id)
    src = d / ("hud.mp4" if (d / "hud.mp4").is_file() else "clean.mp4")
    try:
        if kind == "gif":
            ffmpeg.run(["-t", f"{GIF_SECONDS:g}", "-i", str(src), "-vf",
                        "fps=12,scale=480:-2:flags=lanczos,split[a][b];[a]palettegen=max_colors=128[p];[b][p]paletteuse=dither=bayer",
                        str(d / "preview.gif")])
        else:
            ffmpeg.run(["-i", str(src), "-vf", f"setpts=PTS/{speed},fps={FPS}", "-an", *ffmpeg.ENCODE, str(d / "timelapse.mp4")])
        _update(rec_id, status="ready", error=None, timelapse_speed=speed if kind == "timelapse" else read_meta(rec_id).get("timelapse_speed"))
    except (ffmpeg.FFmpegError, OSError) as exc:
        _update(rec_id, status="ready", error=f"Couldn't make the {kind}: {exc}")
