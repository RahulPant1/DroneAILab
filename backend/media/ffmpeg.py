"""Running ffmpeg safely: one job at a time, few threads (the live simulator keeps the CPU it needs), a time limit,
and plain-English errors. ffmpeg is the system's own (/usr/bin/ffmpeg); nothing is installed."""

from __future__ import annotations

import json
import shutil
import subprocess
import threading
from pathlib import Path

THREADS = 2  # leave the other CPUs to the simulator and the browser
TIMEOUT_S = 600
_lock = threading.Lock()  # one encode at a time: the laptop has 4 CPUs and 9 GB


def available() -> tuple[bool, str]:
    if shutil.which("ffmpeg") and shutil.which("ffprobe"):
        return True, ""
    return False, "ffmpeg isn't installed (it's needed to make videos)."


class FFmpegError(RuntimeError):
    pass


def run(args: list[str], timeout_s: float = TIMEOUT_S) -> None:
    """ffmpeg with these arguments (input/output included). Raises FFmpegError with ffmpeg's last words."""
    cmd = ["ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "error", "-y", "-threads", str(THREADS), *args]
    with _lock:
        try:
            p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout_s)
        except subprocess.TimeoutExpired:
            raise FFmpegError(f"ffmpeg took longer than {timeout_s:.0f} s and was stopped.") from None
    if p.returncode != 0:
        raise FFmpegError((p.stderr or "ffmpeg failed").strip().splitlines()[-1][:300])


def probe(path: Path) -> dict:
    """Width, height and duration (s) of a video file."""
    p = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
                        "stream=width,height:format=duration", "-of", "json", str(path)],
                       capture_output=True, text=True, timeout=60)
    if p.returncode != 0:
        raise FFmpegError("Couldn't read that video.")
    info = json.loads(p.stdout or "{}")
    st = (info.get("streams") or [{}])[0]
    dur = info.get("format", {}).get("duration")
    return {"width": int(st.get("width", 0)), "height": int(st.get("height", 0)),
            "duration_s": float(dur) if dur not in (None, "N/A") else None}


ENCODE = ["-c:v", "libx264", "-preset", "veryfast", "-crf", "23", "-pix_fmt", "yuv420p", "-movflags", "+faststart"]
EVEN = "scale=trunc(iw/2)*2:trunc(ih/2)*2"  # H.264 needs even sizes
