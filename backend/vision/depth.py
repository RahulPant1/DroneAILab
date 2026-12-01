"""Depth from ONE picture: Depth Anything V2 small (24.8 M parameters, Apache-2.0), run with onnxruntime on the CPU.

What the network gives is RELATIVE: a "disparity" (bigger = nearer) that is right only up to an unknown scale and
shift, disparity ≈ a / depth + b. One picture can't tell a toy house 1 m away from a real one 10 m away. To get
metres a drone needs one known distance in the picture. Two ways here:

  - "truth": fit a and b against the true depth of every pixel (only a simulator can: it shows the best possible).
  - "ground": the drone knows its height (baro) and attitude (IMU), so it knows how far the flat ground in the bottom
    of the picture should be. Fit a and b on those ground pixels only (robustly: things standing on the ground
    are left out), then read off every other pixel. This works on a real drone too.

The model (~100 MB) lives in data/models/depth-anything-v2-small/ (downloaded once, pinned; see backend/vision/README
in the lesson). It's loaded on first use (~320 MB of RAM) and unloaded after IDLE_UNLOAD_S without use.
"""

from __future__ import annotations

import json
import threading
import time
from pathlib import Path

import numpy as np

from .render import resize

MODEL_DIR = Path(__file__).resolve().parents[2] / "data" / "models" / "depth-anything-v2-small"
MODEL_FILE = MODEL_DIR / "model.onnx"
MODEL_SHA = "4472b7362082ad9968fee890ca0f1e5aca36b93d"  # onnx-community/depth-anything-v2-small revision
MODEL_URL = f"https://huggingface.co/onnx-community/depth-anything-v2-small/resolve/{MODEL_SHA}/onnx/model.onnx"
MEAN = np.array([0.485, 0.456, 0.406])
STD = np.array([0.229, 0.224, 0.225])
LONG_SIDE_PX = 518  # what the network was trained at; must be a multiple of 14
IDLE_UNLOAD_S = 120.0
THREADS = 3  # leave a core for the simulator

_lock = threading.Lock()
_session = None
_last_used = 0.0
_timer: threading.Timer | None = None


class DepthUnavailable(RuntimeError):
    """onnxruntime isn't installed or the model file isn't there. The message says what to do."""


def available() -> tuple[bool, str]:
    try:
        import onnxruntime  # noqa: F401
    except ImportError:
        return False, "onnxruntime isn't installed: uv pip install --python .venv/bin/python -r backend/requirements-vision.txt"
    if not MODEL_FILE.exists():
        return False, f"The depth model isn't downloaded: python -m backend.vision.depth --download (≈100 MB into {MODEL_DIR})"
    return True, "ok"


def _unload_if_idle() -> None:
    global _session, _timer
    with _lock:
        idle = time.monotonic() - _last_used
        if idle >= IDLE_UNLOAD_S - 1:
            _session, _timer = None, None
        else:
            _timer = threading.Timer(IDLE_UNLOAD_S - idle, _unload_if_idle)
            _timer.daemon = True
            _timer.start()


def _get_session():
    global _session, _timer
    ok, why = available()
    if not ok:
        raise DepthUnavailable(why)
    if _session is None:
        import onnxruntime as ort
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = THREADS
        _session = ort.InferenceSession(str(MODEL_FILE), opts, providers=["CPUExecutionProvider"])
        if _timer is None:
            _timer = threading.Timer(IDLE_UNLOAD_S, _unload_if_idle)
            _timer.daemon = True
            _timer.start()
    return _session


def is_loaded() -> bool:
    return _session is not None


def net_size(h: int, w: int, long_side: int = LONG_SIDE_PX) -> tuple[int, int]:
    """The network's input size: aspect kept, both sides multiples of 14."""
    s = long_side / max(h, w)
    return max(14, int(round(h * s / 14)) * 14), max(14, int(round(w * s / 14)) * 14)


def predict(rgb: np.ndarray, long_side: int = LONG_SIDE_PX) -> np.ndarray:
    """(H, W, 3) colours 0-1 (or uint8) -> (H, W) relative disparity (bigger = nearer), same size as the input."""
    global _last_used
    img = rgb.astype(np.float32) / (255.0 if rgb.dtype == np.uint8 else 1.0)
    h, w = img.shape[:2]
    nh, nw = net_size(h, w, long_side)
    x = (resize(img, nh, nw) - MEAN) / STD
    x = x.transpose(2, 0, 1)[None].astype(np.float32)
    with _lock:
        sess = _get_session()
        out = sess.run(None, {sess.get_inputs()[0].name: x})[0][0]
        _last_used = time.monotonic()
    return resize(out.astype(np.float64), h, w)


# ---- from relative disparity to metres ----

def fit_disparity(disp: np.ndarray, depth_m: np.ndarray, mask: np.ndarray, robust: bool = True,
                  seed: int = 0) -> tuple[float, float] | None:
    """Find a, b with disp ≈ a / depth + b on the masked pixels.

    robust = RANSAC: try many pairs of pixels, keep the a, b that most pixels agree with, then least squares on those.
    Needed for the ground fit: up to half of the "should be ground" pixels can be a wall standing on it, and a plain
    least-squares fit gets dragged toward them. None if there are too few pixels or no sensible fit (a must be > 0)."""
    m = mask & np.isfinite(depth_m) & (depth_m > 0)
    d, inv = disp[m], 1.0 / depth_m[m]
    if len(d) < 50:
        return None
    keep = np.ones(len(d), dtype=bool)
    if robust:
        rng = np.random.default_rng(seed)
        tol = 0.03 * max(float(np.quantile(d, 0.95) - np.quantile(d, 0.05)), 1e-9)
        best = -1
        for _ in range(300):
            i, j = rng.integers(0, len(d), 2)
            if abs(inv[i] - inv[j]) < 1e-3 * max(inv[i], inv[j]):
                continue
            a = (d[i] - d[j]) / (inv[i] - inv[j])
            if a <= 0:
                continue
            b = d[i] - a * inv[i]
            ok = np.abs(a * inv + b - d) < tol
            if ok.sum() > best:
                best, keep = int(ok.sum()), ok
        if best < 50:
            return None
    A = np.stack([inv[keep], np.ones(int(keep.sum()))], axis=1)
    (a, b), *_ = np.linalg.lstsq(A, d[keep], rcond=None)
    if not np.isfinite(a) or a <= 0:
        return None
    return float(a), float(b)


def to_metres(disp: np.ndarray, a: float, b: float, max_m: float = 200.0) -> np.ndarray:
    """depth = a / (disp - b); pixels the fit puts at or beyond the horizon get max_m."""
    with np.errstate(divide="ignore", invalid="ignore"):
        z = a / (disp - b)
    return np.where((z > 0) & np.isfinite(z), np.minimum(z, max_m), max_m)


def ground_mask(flat_depth: np.ndarray, near_m: float = 0.5, far_m: float = 25.0) -> np.ndarray:
    """Pixels to calibrate on: those that would see flat ground between near_m and far_m. Some of them actually see a
    wall or a tree trunk: the robust fit drops those."""
    return np.isfinite(flat_depth) & (flat_depth > near_m) & (flat_depth < far_m)


def ground_calibrate(disp: np.ndarray, flat_depth: np.ndarray, max_beyond: float = 0.1) -> dict:
    """Metres from the ground in view. Returns {"ok", "a", "b", "why"}.

    The check a real drone can do: with the right scale nothing below the horizon can be FARTHER than the ground
    there (you can't see through the ground). If more than `max_beyond` of those pixels end up beyond it, the fit
    locked onto something else (usually: a wall fills the picture and there's no ground to see)."""
    mask = ground_mask(flat_depth)
    fit = fit_disparity(disp, flat_depth, mask)
    if fit is None:
        return {"ok": False, "a": None, "b": None, "why": "not enough ground in view"}
    z = to_metres(disp, *fit)
    below = np.isfinite(flat_depth)
    beyond = float(np.mean(z[below] > 1.3 * flat_depth[below])) if below.any() else 1.0
    if beyond > max_beyond:
        return {"ok": False, "a": None, "b": None,
                "why": f"no ground to measure against ({beyond:.0%} of the picture would be under the ground): "
                       "something big fills the view"}
    return {"ok": True, "a": fit[0], "b": fit[1], "why": "ok"}


def obstacle_ahead(depth_m: np.ndarray, flat_depth: np.ndarray, band: float = 0.3, rise: float = 0.8) -> float | None:
    """Distance to the nearest thing sticking up in the middle `band` of the picture: a pixel nearer than the flat
    ground would be at that pixel (by more than (1 - rise) of it). 5th percentile against single-pixel noise."""
    H, W = depth_m.shape
    c0, c1 = int(W * (0.5 - band / 2)), int(W * (0.5 + band / 2))
    d, g = depth_m[:, c0:c1], flat_depth[:, c0:c1]
    up = np.isfinite(d) & (d < rise * g)
    if up.sum() < 20:
        return None
    return float(np.quantile(d[up], 0.05))


def errors(pred_m: np.ndarray, true_m: np.ndarray, mask: np.ndarray) -> dict:
    """The standard depth-benchmark scores: AbsRel (mean |error| / true depth) and δ1 (share within ×1.25)."""
    m = mask & np.isfinite(true_m) & (true_m > 0)
    p, t = pred_m[m], true_m[m]
    if not len(t):
        return {"abs_rel": None, "delta1": None, "median_err_m": None}
    ratio = np.maximum(p / t, t / p)
    return {"abs_rel": round(float(np.mean(np.abs(p - t) / t)), 3), "delta1": round(float(np.mean(ratio < 1.25)), 3),
            "median_err_m": round(float(np.median(np.abs(p - t))), 2)}


def depth_byte_image(depth_m: np.ndarray, max_m: float, near_m: float = 0.4) -> np.ndarray:
    """For drawing: 255 = near_m or nearer, 1 = max_m or further, 0 = sky / no value. Logarithmic, like the eye:
    0.5 m vs 1 m gets as much colour as 5 m vs 10 m."""
    with np.errstate(divide="ignore", invalid="ignore"):
        f = 1 - np.log(np.clip(depth_m, near_m, max_m) / near_m) / np.log(max_m / near_m)
    out = np.where(np.isfinite(depth_m), 1 + 254 * np.nan_to_num(f), 0)
    return out.astype(np.uint8)


MAX_PHOTO_PX = 1024


def photo_depth(raw_rgb: bytes, w: int, h: int) -> dict:
    """Depth of your own photo (raw RGB bytes from the browser, row by row). Only RELATIVE depth: we don't know your
    camera's height or tilt, so there's nothing to give it metres. Returns a depth picture (255 near .. 1 far)."""
    if not (16 <= w <= MAX_PHOTO_PX and 16 <= h <= MAX_PHOTO_PX):
        raise ValueError(f"Picture size {w} × {h}: each side must be 16-{MAX_PHOTO_PX} pixels.")
    if len(raw_rgb) != w * h * 3:
        raise ValueError(f"Expected {w * h * 3} bytes of RGB, got {len(raw_rgb)}.")
    img = np.frombuffer(raw_rgb, dtype=np.uint8).reshape(h, w, 3)
    t = time.monotonic()
    disp = predict(img)
    lo, hi = np.quantile(disp, [0.02, 0.98])
    rel = np.clip((disp - lo) / max(hi - lo, 1e-9), 0, 1)
    import base64
    return {"w": w, "h": h, "image": base64.b64encode((1 + 254 * rel).astype(np.uint8).tobytes()).decode("ascii"),
            "seconds": round(time.monotonic() - t, 2)}


def info() -> dict:
    ok, why = available()
    meta = {}
    cfg = MODEL_DIR / "preprocessor_config.json"
    if cfg.exists():
        meta = json.loads(cfg.read_text())
    return {"available": ok, "why": why, "loaded": is_loaded(), "model": "Depth Anything V2 small (Apache-2.0)",
            "input_px": meta.get("size", {}).get("height", LONG_SIDE_PX)}


def download() -> None:
    """Fetch the pinned model file into data/models/ (only when asked: `python -m backend.vision.depth --download`)."""
    import httpx
    MODEL_DIR.mkdir(parents=True, exist_ok=True)
    tmp = MODEL_FILE.with_suffix(".part")
    with httpx.stream("GET", MODEL_URL, follow_redirects=True, timeout=60) as r:
        r.raise_for_status()
        with tmp.open("wb") as f:
            for chunk in r.iter_bytes(1 << 20):
                f.write(chunk)
    tmp.rename(MODEL_FILE)


if __name__ == "__main__":
    import sys
    if "--download" in sys.argv:
        download()
        print("saved", MODEL_FILE)
    print(info())
