"""A small ray-casting camera in NumPy: the colour picture a drone camera would take, and the true depth of each pixel.

Camera frame = the computer-vision convention (OpenCV, COLMAP): x right, y down, z forward (out of the lens).
World frame = ENU (x east, y north, z up). A pixel's ray is kept with z = 1 in the camera frame, so the distance `t`
along it IS the pixel's depth (distance along the optical axis), the quantity depth networks predict.

The scene: upright boxes (walls, trees, buildings), the ground (flat at z = 0, or a Terrain height grid) and the sky.
Surfaces get procedural texture (multi-scale value noise) so feature detectors and depth networks have something to
see; texture finer than a pixel is faded out (cheap anti-aliasing), otherwise far ground sparkles.
"""

from __future__ import annotations

import math
import struct
import zlib
from dataclasses import dataclass

import numpy as np

from backend.autonomy.world import Box

SUN_DIR = np.array([0.45, -0.35, 0.82]) / np.linalg.norm([0.45, -0.35, 0.82])  # high sun from the south-east
SKY_TOP = np.array([0.36, 0.56, 0.86])
SKY_HORIZON = np.array([0.78, 0.86, 0.95])
FOG_M = 450.0  # aerial perspective: far things fade toward the sky colour
PIXEL_NOISE = 0.01

KIND_SKY, KIND_GROUND = 0, 1  # kind >= 2: box index + 2


@dataclass(frozen=True)
class Camera:
    """A pinhole camera: picture size and horizontal field of view. No lens distortion."""

    width: int = 320
    height: int = 240
    hfov_deg: float = 70.0

    @property
    def focal_px(self) -> float:
        return (self.width / 2) / math.tan(math.radians(self.hfov_deg) / 2)

    def K(self) -> np.ndarray:
        f = self.focal_px
        return np.array([[f, 0, self.width / 2], [0, f, self.height / 2], [0, 0, 1.0]])

    def rays_cam(self) -> np.ndarray:
        """(H, W, 3) ray per pixel centre in the camera frame, with z = 1."""
        f = self.focal_px
        u, v = np.meshgrid(np.arange(self.width) + 0.5 - self.width / 2, np.arange(self.height) + 0.5 - self.height / 2)
        return np.stack([u / f, v / f, np.ones_like(u)], axis=-1)


def look_rotation(yaw_rad: float, pitch_rad: float, roll_rad: float = 0.0) -> np.ndarray:
    """Camera-to-world rotation (columns = the camera's right, down and forward axes in the world).
    yaw = heading, counter-clockwise from east; pitch < 0 looks down (-90° = straight down, top of picture = heading)."""
    cy, sy, cp, sp = math.cos(yaw_rad), math.sin(yaw_rad), math.cos(pitch_rad), math.sin(pitch_rad)
    fwd = np.array([cp * cy, cp * sy, sp])
    right = np.array([sy, -cy, 0.0])
    down = np.cross(fwd, right)
    if roll_rad:
        c, s = math.cos(roll_rad), math.sin(roll_rad)
        right, down = c * right + s * down, -s * right + c * down
    return np.column_stack([right, down, fwd])


# ---- texture ----

def _hash01(ix: np.ndarray, iy: np.ndarray, seed: int) -> np.ndarray:
    """A repeatable pseudo-random number in [0, 1) for each integer lattice point."""
    h = (ix.astype(np.int64).astype(np.uint64) * np.uint64(374761393)
         + iy.astype(np.int64).astype(np.uint64) * np.uint64(668265263) + np.uint64(seed * 1442695041 % 2**32))
    h &= np.uint64(0xFFFFFFFF)
    h = ((h ^ (h >> np.uint64(13))) * np.uint64(1274126177)) & np.uint64(0xFFFFFFFF)
    h ^= h >> np.uint64(16)
    return h.astype(np.float64) / 2.0**32


def value_noise(x: np.ndarray, y: np.ndarray, scale_m: float, seed: int = 0) -> np.ndarray:
    """Smooth noise in [0, 1] with blobs about `scale_m` across."""
    fx, fy = x / scale_m, y / scale_m
    ix, iy = np.floor(fx), np.floor(fy)
    tx, ty = fx - ix, fy - iy
    tx, ty = tx * tx * (3 - 2 * tx), ty * ty * (3 - 2 * ty)
    a, b = _hash01(ix, iy, seed), _hash01(ix + 1, iy, seed)
    c, d = _hash01(ix, iy + 1, seed), _hash01(ix + 1, iy + 1, seed)
    return (a * (1 - tx) + b * tx) * (1 - ty) + (c * (1 - tx) + d * tx) * ty


def fractal(x: np.ndarray, y: np.ndarray, scales: tuple[float, ...], footprint_m: np.ndarray, seed: int = 0) -> np.ndarray:
    """Several octaves of noise, centred on 0 (about -0.5..0.5). Octaves smaller than ~2 pixels are faded out."""
    out = np.zeros_like(x)
    for k, s in enumerate(scales):
        w = np.clip(1.5 - footprint_m / (0.5 * s), 0.0, 1.0)
        out += w * (value_noise(x, y, s, seed + 17 * k) - 0.5)
    return out / max(1.0, len(scales) ** 0.5)


def ground_albedo(x: np.ndarray, y: np.ndarray, footprint_m: np.ndarray, seed: int = 0) -> np.ndarray:
    """(N, 3) colour of the ground: grass with darker and lighter patches, bare-soil spots and small stones."""
    n = fractal(x, y, (0.35, 1.1, 3.5, 11.0, 35.0), footprint_m, seed)
    soil = np.clip((value_noise(x, y, 9.0, seed + 5) - 0.72) * 8.0, 0.0, 1.0)  # bare patches
    stones = np.clip((value_noise(x, y, 0.6, seed + 9) - 0.86) * 12.0, 0.0, 1.0) * np.clip(1.5 - footprint_m / 0.3, 0, 1)
    grass = np.stack([0.30 + 0.55 * n, 0.46 + 0.7 * n, 0.20 + 0.35 * n], axis=-1)
    dirt = np.stack([0.50 + 0.4 * n, 0.40 + 0.35 * n, 0.28 + 0.3 * n], axis=-1)
    col = grass * (1 - soil[:, None]) + dirt * soil[:, None]
    return col * (1 - stones[:, None]) + 0.78 * stones[:, None]


def box_albedo(index: int, box: Box, u: np.ndarray, v: np.ndarray, footprint_m: np.ndarray) -> np.ndarray:
    """(N, 3) colour of a box face at in-face coordinates (u, v). Thin tall boxes are tree trunks; others walls."""
    n = fractal(u, v, (0.15, 0.5, 1.6), footprint_m, seed=100 + index)
    thin = max(box.x_max - box.x_min, box.y_max - box.y_min) < 0.8 and box.height_m > 3
    if thin:  # bark
        base = np.array([0.36, 0.26, 0.17])
    else:  # painted walls, one tint per box
        hue = _hash01(np.array([index]), np.array([3]), 11)[0]
        base = np.array([0.74, 0.70, 0.64]) + 0.05 * np.array([math.cos(6.28 * hue), math.cos(6.28 * hue + 2), math.cos(6.28 * hue + 4)])
    return np.clip(base[None, :] * (1.0 + 0.8 * n[:, None]), 0, 1)


# ---- ray casting ----

def _intersect_boxes(origin: np.ndarray, rays: np.ndarray, boxes: list[Box]) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """For (N, 3) rays: depth to the nearest box (inf = none), which box, and which axis its face is on (0/1/2)."""
    n = len(rays)
    best_t = np.full(n, np.inf)
    best_i = np.full(n, -1)
    best_axis = np.zeros(n, dtype=int)
    with np.errstate(divide="ignore", invalid="ignore"):
        inv = 1.0 / rays
    for i, b in enumerate(boxes):
        lo = np.array([b.x_min, b.y_min, 0.0]) - origin
        hi = np.array([b.x_max, b.y_max, b.height_m]) - origin
        with np.errstate(invalid="ignore"):
            t1, t2 = lo * inv, hi * inv
        tmin, tmax = np.minimum(t1, t2), np.maximum(t1, t2)
        tmin = np.where(np.isnan(tmin), -np.inf, tmin)
        tmax = np.where(np.isnan(tmax), np.inf, tmax)
        near, far = tmin.max(axis=1), tmax.min(axis=1)
        hit = (near <= far) & (near > 1e-6) & (near < best_t)
        best_t = np.where(hit, near, best_t)
        best_i = np.where(hit, i, best_i)
        best_axis = np.where(hit, tmin.argmax(axis=1), best_axis)
    return best_t, best_i, best_axis


def terrain_heights(terrain, x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """Vectorised Terrain.height: bilinear grid, flattened take-off spot, nearest edge value outside."""
    rows, cols = terrain.heights_m.shape
    fx = np.clip((x - terrain.x_min_m) / terrain.cell_m, 0.0, cols - 1.000001)
    fy = np.clip((y - terrain.y_min_m) / terrain.cell_m, 0.0, rows - 1.000001)
    c, r = fx.astype(int), fy.astype(int)
    tx, ty = fx - c, fy - r
    h = terrain.heights_m
    raw = (h[r, c] * (1 - tx) + h[r, c + 1] * tx) * (1 - ty) + (h[r + 1, c] * (1 - tx) + h[r + 1, c + 1] * tx) * ty
    from backend.sim.terrain import HOME_BLEND_M, HOME_FLAT_M
    s = np.clip((np.hypot(x, y) - HOME_FLAT_M) / (HOME_BLEND_M - HOME_FLAT_M), 0.0, 1.0)
    return raw * s * s * (3 - 2 * s)


def _intersect_ground(origin: np.ndarray, rays: np.ndarray, terrain=None) -> np.ndarray:
    """Depth to the ground (inf = the ray goes up). Terrain: fixed-point iteration, for cameras looking down."""
    rz = rays[:, 2]
    down = rz < -1e-6
    t = np.full(len(rays), np.inf)
    if terrain is None:
        t[down] = origin[2] / -rz[down]
        return t
    r = rays[down]
    tk = origin[2] / -r[:, 2]
    for _ in range(10):  # t = (camera height - ground height at t) / downward speed: converges for slopes < ~1
        tk = (origin[2] - terrain_heights(terrain, origin[0] + tk * r[:, 0], origin[1] + tk * r[:, 1])) / -r[:, 2]
    t[down] = np.maximum(tk, 1e-3)
    return t


def render(cam: Camera, pos_m, R_wc: np.ndarray, boxes: list[Box] = (), terrain=None, seed: int = 0,
           rng: np.random.Generator | None = None, ground_fn=None, box_colours: dict | None = None) -> dict:
    """What the camera at `pos_m` with orientation `R_wc` sees.
    `ground_fn(x, y, footprint_m)` -> (N, 3) colours paints the ground (default: grass, `ground_albedo`).
    `box_colours` {box index: (r, g, b)} paints those boxes one colour (a car, a person's jacket).

    Returns {"rgb": (H, W, 3) floats 0-1, "depth_m": (H, W) depth along the optical axis (inf = sky),
    "kind": (H, W) 0 sky / 1 ground / 2+ box index + 2, "normal": (H, W, 3) surface normals}."""
    origin = np.asarray(pos_m, dtype=float)
    rc = cam.rays_cam().reshape(-1, 3)
    rays = rc @ R_wc.T  # world frame; still t = depth
    unit_len = np.linalg.norm(rays, axis=1)
    tg = _intersect_ground(origin, rays, terrain)
    tb, bi, axis = _intersect_boxes(origin, rays, list(boxes)) if boxes else (np.full(len(rays), np.inf),) * 3
    use_box = tb < tg
    t = np.where(use_box, tb, tg)
    kind = np.where(np.isfinite(t), np.where(use_box, bi + 2, KIND_GROUND), KIND_SKY).astype(int)
    hit = origin + np.where(np.isfinite(t), t, 0.0)[:, None] * rays
    footprint = np.where(np.isfinite(t), t, 1e3) * unit_len / cam.focal_px  # metres per pixel at the hit

    col = np.zeros((len(rays), 3))
    normal = np.zeros((len(rays), 3))
    g = kind == KIND_GROUND
    if g.any():
        nz = np.ones(int(g.sum()))
        n_g = np.stack([np.zeros_like(nz), np.zeros_like(nz), nz], axis=-1)
        if terrain is not None:
            e = 0.5 * terrain.cell_m
            hx, hy = hit[g, 0], hit[g, 1]
            dzdx = (terrain_heights(terrain, hx + e, hy) - terrain_heights(terrain, hx - e, hy)) / (2 * e)
            dzdy = (terrain_heights(terrain, hx, hy + e) - terrain_heights(terrain, hx, hy - e)) / (2 * e)
            n_g = np.stack([-dzdx, -dzdy, nz], axis=-1)
            n_g /= np.linalg.norm(n_g, axis=1, keepdims=True)
        # A grazing view squeezes each pixel's footprint along the ground: widen it so texture fades in time.
        graze = np.abs((rays[g] / unit_len[g, None]) @ np.array([0, 0, 1.0])).clip(0.05, 1)
        paint = ground_fn or (lambda x, y, fp: ground_albedo(x, y, fp, seed))
        col[g] = paint(hit[g, 0], hit[g, 1], footprint[g] / graze)
        normal[g] = n_g
    for i in np.unique(bi[use_box]) if boxes else []:
        m = use_box & (bi == i)
        a = axis[m]
        b = boxes[i]
        p = hit[m]
        u = np.where(a == 0, p[:, 1], p[:, 0])
        v = np.where(a == 2, p[:, 1], p[:, 2])
        if box_colours and int(i) in box_colours:
            n = fractal(u, v, (0.2, 0.6), footprint[m], seed=7)
            col[m] = np.clip(np.asarray(box_colours[int(i)], float)[None, :] * (1.0 + 0.15 * n[:, None]), 0, 1)
        else:
            col[m] = box_albedo(int(i), b, u, v, footprint[m])
        nrm = np.zeros((int(m.sum()), 3))
        nrm[np.arange(len(a)), a] = -np.sign(rays[m][np.arange(len(a)), a])
        normal[m] = nrm
    lit = 0.38 + 0.62 * np.clip(normal @ SUN_DIR, 0.0, 1.0)
    col *= lit[:, None]
    elev = (rays[:, 2] / unit_len).clip(-1, 1)
    sky = SKY_HORIZON + (SKY_TOP - SKY_HORIZON) * np.clip(elev, 0, 1)[:, None] ** 0.6
    fog = 1.0 - np.exp(-np.where(np.isfinite(t), t * unit_len, 1e9) / FOG_M)
    col = col * (1 - fog[:, None]) + sky * fog[:, None]
    if rng is not None:
        col += PIXEL_NOISE * rng.standard_normal(col.shape)
    H, W = cam.height, cam.width
    return {"rgb": np.clip(col, 0, 1).reshape(H, W, 3), "depth_m": t.reshape(H, W), "kind": kind.reshape(H, W),
            "normal": normal.reshape(H, W, 3)}


def flat_ground_depth(cam: Camera, R_wc: np.ndarray, height_m: float) -> np.ndarray:
    """The depth each pixel WOULD have if there were nothing but flat ground `height_m` below the camera (inf above
    the horizon). Needs only the camera's height and attitude: what a real drone knows from its baro and IMU."""
    rays = cam.rays_cam().reshape(-1, 3) @ R_wc.T
    rz = rays[:, 2]
    with np.errstate(divide="ignore"):
        t = np.where(rz < -1e-6, height_m / -rz, np.inf)
    return t.reshape(cam.height, cam.width)


# ---- images in and out ----

def to_uint8(img: np.ndarray) -> np.ndarray:
    return (np.clip(img, 0, 1) * 255 + 0.5).astype(np.uint8)


def encode_png(img: np.ndarray) -> bytes:
    """(H, W) or (H, W, 3) uint8 -> PNG bytes (no compression tricks; enough for COLMAP and browsers)."""
    a = np.ascontiguousarray(img)
    h, w = a.shape[:2]
    color = 2 if a.ndim == 3 else 0
    raw = b"".join(b"\x00" + a[r].tobytes() for r in range(h))

    def chunk(tag: bytes, data: bytes) -> bytes:
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, color, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


def resize(img: np.ndarray, h: int, w: int) -> np.ndarray:
    """Bilinear resize of (H, W) or (H, W, C) floats (pixel-centre aligned)."""
    H, W = img.shape[:2]
    ys = ((np.arange(h) + 0.5) * H / h - 0.5).clip(0, H - 1)
    xs = ((np.arange(w) + 0.5) * W / w - 0.5).clip(0, W - 1)
    y0, x0 = ys.astype(int), xs.astype(int)
    y1, x1 = np.minimum(y0 + 1, H - 1), np.minimum(x0 + 1, W - 1)
    ty, tx = ys - y0, xs - x0
    if img.ndim == 3:
        ty, tx = ty[:, None, None], tx[None, :, None]
    else:
        ty, tx = ty[:, None], tx[None, :]
    top = img[y0][:, x0] * (1 - tx) + img[y0][:, x1] * tx
    bot = img[y1][:, x0] * (1 - tx) + img[y1][:, x1] * tx
    return top * (1 - ty) + bot * ty
