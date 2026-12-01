"""🎞 Videos from pictures: a Lab experiment's camera frames (or any sequence of pictures) -> an MP4 in the 🎬 Videos
gallery. The browser draws each frame exactly as the Lab shows it (colour maps, captions) and sends JPEGs; ffmpeg
joins them at the chosen frame rate."""

from __future__ import annotations

import base64
import threading

from . import ffmpeg
from . import recordings as R

MAX_FRAMES = 600
MAX_BYTES = 60 * 2**20


def make_video(title: str, fps: float, frames_b64: list[str], scene: str = "Lab") -> str:
    """Start making the video; returns the recording id (status: processing -> ready | error)."""
    if not 1 <= len(frames_b64) <= MAX_FRAMES:
        raise ValueError(f"Between 1 and {MAX_FRAMES} frames.")
    if not 0.25 <= float(fps) <= 60:
        raise ValueError("Frame rate between 0.25 and 60 per second.")
    rec_id, raw = R.new_recording(title, scene)
    d = raw.parent
    total = 0
    try:
        for k, b in enumerate(frames_b64):
            data = base64.b64decode(str(b).split(",", 1)[-1], validate=False)
            total += len(data)
            if total > MAX_BYTES:
                raise ValueError("Those pictures are too big together.")
            if not data.startswith(b"\xff\xd8"):
                raise ValueError("Frames must be JPEG pictures.")
            (d / f"frame_{k:05d}.jpg").write_bytes(data)
    except (ValueError, TypeError):
        R.delete(rec_id)
        raise
    R._update(rec_id, status="processing", kind="frames", fps=float(fps))
    threading.Thread(target=_encode, args=(rec_id, float(fps)), daemon=True).start()
    return rec_id


def _encode(rec_id: str, fps: float) -> None:
    d = R._dir(rec_id)
    try:
        # each picture shown for 1/fps s; the output itself at a normal 30 fps (players dislike 1 fps files)
        ffmpeg.run(["-framerate", f"{fps:g}", "-i", str(d / "frame_%05d.jpg"),
                    "-vf", f"fps=30,{ffmpeg.EVEN}", *ffmpeg.ENCODE, str(d / "clean.mp4")])
        info = ffmpeg.probe(d / "clean.mp4")
        ffmpeg.run(["-i", str(d / "clean.mp4"), "-frames:v", "1", "-vf", "scale=320:-2", str(d / "thumb.jpg")])
        R._update(rec_id, status="ready", width=info["width"], height=info["height"], duration_s=info["duration_s"])
    except (ffmpeg.FFmpegError, OSError) as exc:
        R._update(rec_id, status="error", error=str(exc))
    finally:
        for f in d.glob("frame_*.jpg"):
            f.unlink(missing_ok=True)
    R._prune()
