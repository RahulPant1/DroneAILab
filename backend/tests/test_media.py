"""🎬 Flight recordings (backend/media/): the HUD and SRT files, ffmpeg processing, frames -> video, the API."""

from __future__ import annotations

import base64
import subprocess
import time

import pytest
from fastapi.testclient import TestClient

from backend.media import ffmpeg as FF
from backend.media import frames as FR
from backend.media import recordings as R

needs_ffmpeg = pytest.mark.skipif(not FF.available()[0], reason="ffmpeg not installed")

SAMPLES = [{"t": k * 0.1, "x": k * 0.3, "y": 0.0, "alt": 2 + k * 0.05, "spd": 3.0, "hdg": 90, "bat": 99.0,
            "scene": "🌍 Open world", "mode": "flying", "info": "📦 carrying 0.12 kg → the Windmill"} for k in range(30)]


@pytest.fixture(autouse=True)
def _tmp_store(tmp_path, monkeypatch):
    monkeypatch.setattr(R, "REC_DIR", tmp_path / "recordings")


def _wait(rec_id: str, busy=("processing", "working", "uploading")) -> dict:
    for _ in range(300):
        m = R.read_meta(rec_id)
        if m["status"] not in busy:
            return m
        time.sleep(0.1)
    raise AssertionError("ffmpeg took too long")


def test_srt_and_hud_text(tmp_path):
    R.write_srt(SAMPLES, tmp_path / "t.srt")
    srt = (tmp_path / "t.srt").read_text()
    assert srt.startswith("1\n00:00:00,000 --> 00:00:00,100") and "[rel_alt: 2.00]" in srt and "[battery: 99]" in srt
    R.write_ass(SAMPLES, [{"t": 1.0, "text": "✅ Delivered to the Windmill in 43 s! +123 points (score 123)."}],
                1280, 720, "Open world", tmp_path / "h.ass")
    ass = (tmp_path / "h.ass").read_text()
    assert "PlayResX: 1280" in ass and "ALT   2.0 m" in ass
    assert "Delivered to the Windmill in 43 s!" in ass and "score 123" not in ass  # first sentence only, no emoji
    assert "Open world · flying" in ass and "Open world · Open world" not in ass


@needs_ffmpeg
def test_a_recording_becomes_mp4_hud_and_srt():
    rec_id, raw = R.new_recording("🎈 Test", "Free fly")
    subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-f", "lavfi", "-i", "testsrc=size=640x360:rate=30:duration=3",
                    "-c:v", "libvpx", "-b:v", "1M", str(raw)], check=True)
    R.process(rec_id, SAMPLES, [{"t": 1.0, "text": "✅ Delivered!"}])
    m = _wait(rec_id)
    assert m["status"] == "ready" and m["width"] == 640 and m["title"] == "🎈 Test"
    assert {"clean.mp4", "hud.mp4", "telemetry.srt", "thumb.jpg"} <= set(m["files"]) and "raw.webm" not in m["files"]
    R.make_extra(rec_id, "timelapse", 4)
    m = _wait(rec_id)
    assert "timelapse.mp4" in m["files"] and FF.probe(R.file_path(rec_id, "timelapse.mp4"))["duration_s"] < 1.5
    with pytest.raises(ValueError):
        R.file_path(rec_id, "../meta.json")


@needs_ffmpeg
def test_frames_become_a_video(tmp_path):
    subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-f", "lavfi", "-i", "testsrc=size=160x120:rate=1:duration=6",
                    str(tmp_path / "f_%02d.jpg")], check=True)
    frames = [base64.b64encode(p.read_bytes()).decode() for p in sorted(tmp_path.glob("f_*.jpg"))]
    rec_id = FR.make_video("Lab 16 film", 4, frames)
    m = _wait(rec_id)
    assert m["status"] == "ready" and m["kind"] == "frames" and m["duration_s"] == pytest.approx(1.5, abs=0.1)
    with pytest.raises(ValueError):
        FR.make_video("bad", 4, [base64.b64encode(b"not a jpeg").decode()])


@needs_ffmpeg
def test_api_upload_process_list_delete(tmp_path):
    from backend import api
    c = TestClient(api.app)
    raw = tmp_path / "x.webm"
    subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-f", "lavfi", "-i", "testsrc=size=320x240:rate=30:duration=2",
                    "-c:v", "libvpx", str(raw)], check=True)
    rec_id = c.post("/api/recordings?title=Hello", content=raw.read_bytes()).json()["id"]
    assert c.post(f"/api/recordings/{rec_id}/process", json={"samples": SAMPLES, "events": []}).status_code == 200
    assert _wait(rec_id)["status"] == "ready"
    assert [m["id"] for m in c.get("/api/recordings").json()] == [rec_id]
    assert c.get(f"/api/recordings/{rec_id}/file/hud.mp4").status_code == 200
    assert c.get(f"/api/recordings/{rec_id}/file/meta.json").status_code == 404
    assert c.post("/api/recordings", content=b"tiny").status_code == 400
    assert c.delete(f"/api/recordings/{rec_id}").status_code == 200 and c.get("/api/recordings").json() == []
