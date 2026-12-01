"""🌦 Night, fog and rain: what they do to a drone's sensors.

CAMERAS (the flow camera, the place camera, the landing camera) - a post-process on the rendered picture:
  - LIGHT: dusk and night scale the scene's light down (daylight 1, dusk 0.25, night 0.015).
  - 💡 A DOWNWARD LIGHT on the drone adds light that fades with distance squared (inverse-square law): strong a metre
    or two up, nearly nothing at ten.
  - FOG: light from a surface d metres away is dimmed by e^(-3.9 d / V), V = the visibility (the meteorological
    definition: at d = V only 2 % of the contrast is left), and replaced by grey fog glow. Texture washes out.
  - RAIN: bright streaks in every frame (drops close to the lens), different each time.
  - AUTO-EXPOSURE: a camera in the dark turns its gain up to keep the picture bright... and turns the noise up with
    it. That's why phone night photos are grainy, and why optical flow fails at night without a light.
LIDAR (the 2D lidars) - on the measured ranges:
  - FOG shortens the range (the laser's light is scattered): about a third of the visibility.
  - RAIN: some beams hit drops and come back with nothing; others hit a drop close by and report a false obstacle.
    Random false hits don't repeat, so a log-odds map (lesson 26) mostly ignores them.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass

import numpy as np

LIGHTS = {"day": 1.0, "dusk": 0.25, "night": 0.015}
RAINS = {"none": (0, 0.0, 0.0), "light": (10, 0.03, 0.02), "heavy": (36, 0.12, 0.06)}  # streaks per 64², drop, false
LED_K = 1.6  # the downward light's strength: adds LED_K / d² x the surface's daylight brightness (capped)
LED_CAP = 1.4
TARGET_MEAN = 0.42  # auto-exposure aims for this average brightness
MAX_GAIN = 64.0
BASE_NOISE = 0.01  # the camera's own noise at gain 1 (render.PIXEL_NOISE)
FOG_LIDAR_SHARE = 0.35  # a lidar sees about this share of the visibility in fog
MIN_VISIBILITY_M, MAX_VISIBILITY_M = 10.0, 2000.0


@dataclass(frozen=True)
class Conditions:
    light: str = "day"  # day | dusk | night
    fog_m: float | None = None  # visibility in metres (None = clear air)
    rain: str = "none"  # none | light | heavy
    led: bool = False  # 💡 a downward light under the drone

    def __post_init__(self) -> None:
        if self.light not in LIGHTS:
            raise ValueError(f"Light: one of {', '.join(LIGHTS)}.")
        if self.rain not in RAINS:
            raise ValueError(f"Rain: one of {', '.join(RAINS)}.")
        if self.fog_m is not None and not MIN_VISIBILITY_M <= float(self.fog_m) <= MAX_VISIBILITY_M:
            raise ValueError(f"Fog visibility between {MIN_VISIBILITY_M:g} and {MAX_VISIBILITY_M:g} m (or none).")

    @property
    def clear(self) -> bool:
        """Daylight, clear air, no rain (and no light, which wouldn't matter much): the sensors work as before."""
        return self.light == "day" and self.fog_m is None and self.rain == "none" and not self.led

    def to_dict(self) -> dict:
        return asdict(self)


CLEAR = Conditions()


def camera(img: np.ndarray, depth_m, c: Conditions, rng: np.random.Generator) -> tuple[np.ndarray, float]:
    """A daylight, noise-free picture (H, W) or (H, W, 3), 0-1, and each pixel's distance (array or one number)
    -> the picture these conditions give, with the camera's auto-exposure and noise. Also returns the gain used."""
    rgb = img.astype(float)
    d = np.asarray(depth_m, float)
    d = np.where(np.isfinite(d), d, 1e3)
    if rgb.ndim == 3 and d.ndim == 2:
        d = d[..., None]
    lit = rgb * LIGHTS[c.light]
    if c.led:
        lit = lit + rgb * np.clip(LED_K / np.maximum(d, 0.3) ** 2, 0.0, LED_CAP)
    if c.fog_m:
        tau = np.exp(-3.912 * d / float(c.fog_m))
        glow = 0.75 * LIGHTS[c.light] + (0.08 if c.led else 0.0)  # fog lit by the day (or the drone's own light)
        lit = lit * tau + glow * (1.0 - tau)
    n_streaks = RAINS[c.rain][0]
    if n_streaks:
        lit = _streaks(lit, n_streaks, max(LIGHTS[c.light], 0.15 if c.led else 0.0), rng)
    gain = float(np.clip(TARGET_MEAN / max(float(lit.mean()), 1e-5), 1.0, MAX_GAIN))
    out = lit * gain + BASE_NOISE * gain * rng.standard_normal(lit.shape)
    return np.clip(out, 0.0, 1.0), gain


def _streaks(img: np.ndarray, per_64sq: int, brightness: float, rng: np.random.Generator) -> np.ndarray:
    """Raindrops close to the lens: short bright streaks, new every frame."""
    out = img.copy()
    H, W = img.shape[:2]
    n = max(1, int(round(per_64sq * H * W / 4096)))
    for _ in range(n):
        y, x = rng.integers(0, H), rng.integers(0, W)
        L = int(rng.integers(3, max(4, H // 6)))
        a = math.pi / 2 + rng.normal(0, 0.35)
        ys = np.clip((y + np.arange(L) * math.sin(a)).astype(int), 0, H - 1)
        xs = np.clip((x + np.arange(L) * math.cos(a)).astype(int), 0, W - 1)
        out[ys, xs] = out[ys, xs] + brightness * 0.6
    return out


def lidar(ranges: np.ndarray, max_m: float, c: Conditions, rng: np.random.Generator) -> np.ndarray:
    """Measured lidar ranges (max_m = nothing came back) -> what fog and rain make of them."""
    r = np.asarray(ranges, float).copy()
    if c.fog_m:
        reach = max(2.0, FOG_LIDAR_SHARE * float(c.fog_m))
        r = np.where(r > reach, max_m, r)
    _, p_drop, p_false = RAINS[c.rain]
    if p_drop:
        n = len(r)
        r[rng.random(n) < p_drop] = max_m
        false = rng.random(n) < p_false
        r[false] = rng.uniform(0.3, 2.5, int(false.sum()))
    return r


def lidar_reach_m(max_m: float, c: Conditions) -> float:
    return min(max_m, max(2.0, FOG_LIDAR_SHARE * float(c.fog_m))) if c.fog_m else max_m
