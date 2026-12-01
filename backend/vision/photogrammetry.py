"""Photogrammetry: survey photos -> where each photo was taken + a 3D point cloud -> a height map you can fly over.

The pipeline (COLMAP via pycolmap, BSD licence, CPU only here):
  1. SIFT features: thousands of distinctive little patches per photo.
  2. Matching: the same patch found in two photos. Then a geometric check (the epipolar constraint) throws out
     matches that can't be the same 3D point.
  3. Structure from motion: start from two photos, triangulate their shared points, add photos one by one
     (each placed from points it sees), and keep refining everything together (bundle adjustment).
  4. The result has no scale, position or north: SfM alone can't know them. Line up the photo positions it found
     with the GPS tag of each photo (a similarity transform: scale + rotation + shift): now it's in metres, ENU.
  5. Points -> a height grid (median per cell) -> a DroneLab terrain (data/terrain/<id>/), so you can fly it.

In the simulator we know the true ground, so every step can be graded: how far each photo position is from the truth
(better than any single GPS tag: the fit averages them), and how wrong the heights are.

Your own photos: `python -m backend.vision.photogrammetry --photos DIR` runs steps 1-3 and writes a .ply point cloud
(no GPS alignment: we don't read EXIF here, so the cloud has COLMAP's own scale and axes).
"""

from __future__ import annotations

import math
import shutil
import tempfile
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from backend.sim import terrain as terrain_mod
from backend.sim.terrain import Terrain

from .render import Camera, encode_png, look_rotation, render, terrain_heights, to_uint8

PHOTO_CAMERA = Camera(640, 480, 70.0)
MAX_PHOTOS = 80
FEATURES_PER_PHOTO = 2500
THREADS = 3
GRID_CELL_M = 2.0


class PhotogrammetryUnavailable(RuntimeError):
    """pycolmap isn't installed."""


def available() -> tuple[bool, str]:
    try:
        import pycolmap  # noqa: F401
    except ImportError:
        return False, "pycolmap isn't installed: uv pip install --python .venv/bin/python -r backend/requirements-vision.txt"
    return True, "ok"


@dataclass
class Photo:
    name: str
    pos_m: np.ndarray       # TRUE camera centre (ENU)
    R_wc: np.ndarray        # TRUE camera-to-world rotation
    geotag_m: np.ndarray    # what the drone's GPS said when it took it


def plan_survey(centre: tuple[float, float], size_m: tuple[float, float], alt_m: float, front_overlap: float,
                side_overlap: float, cam: Camera = PHOTO_CAMERA) -> list[tuple[float, float, float]]:
    """Lawnmower photo positions (x, y, yaw): lines running east-west, alternate direction, spaced for the overlaps.
    The footprint is for flat ground `alt_m` below; hills come closer and shrink it (less overlap over hilltops)."""
    hw = alt_m * math.tan(math.radians(cam.hfov_deg) / 2)          # half the footprint across the picture
    hh = hw * cam.height / cam.width                                # half the footprint along it
    # Heading east: the top of the picture points east, so "along the picture" (its height) is along the line.
    step = max(2 * hh * (1 - front_overlap), 1.0)
    spacing = max(2 * hw * (1 - side_overlap), 1.0)
    w, d = size_m
    n_lines = max(2, int(math.ceil(d / spacing)) + 1)
    n_per = max(2, int(math.ceil(w / step)) + 1)
    out = []
    for i in range(n_lines):
        y = centre[1] - d / 2 + i * d / (n_lines - 1)
        xs = [centre[0] - w / 2 + j * w / (n_per - 1) for j in range(n_per)]
        yaw = 0.0
        if i % 2:
            xs, yaw = xs[::-1], math.pi
        out += [(x, y, yaw) for x in xs]
    return out


def take_photos(terrain: Terrain, positions, alt_m: float, folder: Path, gps_sigma_m: float, seed: int = 0,
                tilt_deg: float = 2.0, cam: Camera = PHOTO_CAMERA) -> list[Photo]:
    """Render each photo from its TRUE pose (with a little random tilt, like a real drone in the wind) and save it
    as PNG. The geotag = true position + GPS error (vertical error 1.5 × horizontal, like real GPS)."""
    rng = np.random.default_rng(seed)
    folder.mkdir(parents=True, exist_ok=True)
    photos = []
    for k, (x, y, yaw) in enumerate(positions):
        pitch = math.radians(-90 + rng.normal(0, tilt_deg))
        roll = math.radians(rng.normal(0, tilt_deg))
        R = look_rotation(yaw + math.radians(rng.normal(0, tilt_deg)), pitch, roll)
        pos = np.array([x, y, alt_m])
        img = render(cam, pos, R, terrain=terrain, seed=seed, rng=rng)["rgb"]
        name = f"photo_{k:03d}.png"
        (folder / name).write_bytes(encode_png(to_uint8(img)))
        tag = pos + rng.normal(0, gps_sigma_m, 3) * np.array([1, 1, 1.5])
        photos.append(Photo(name, pos, R, tag))
    return photos


def umeyama(src: np.ndarray, dst: np.ndarray) -> tuple[float, np.ndarray, np.ndarray]:
    """Best scale s, rotation R, shift t with dst ≈ s R src + t (least squares; Umeyama 1991)."""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    a, b = src - mu_s, dst - mu_d
    U, S, Vt = np.linalg.svd(b.T @ a / len(src))
    D = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        D[2, 2] = -1
    R = U @ D @ Vt
    s = float(np.trace(np.diag(S) @ D) / a.var(0).sum())
    return s, R, mu_d - s * R @ mu_s


def run_colmap(image_dir: Path, work: Path, cam: Camera | None = None, log=print) -> dict:
    """COLMAP steps 1-3. Returns {"reconstruction": the largest model (or None), "times_s": {...}, "pairs": n}.
    cam given = a calibrated camera (its focal length is fixed); None = COLMAP guesses the focal length from the
    picture size and refines it (self-calibration)."""
    ok, why = available()
    if not ok:
        raise PhotogrammetryUnavailable(why)
    import pycolmap
    pycolmap.logging.minloglevel = 2  # errors only: its INFO lines are many hundreds per run
    db = work / "database.db"
    if db.exists():
        db.unlink()
    out = work / "sparse"
    out.mkdir(parents=True, exist_ok=True)
    times = {}
    reader = pycolmap.ImageReaderOptions()
    reader.camera_model = "SIMPLE_RADIAL"
    if cam is not None:
        reader.camera_params = f"{cam.focal_px},{cam.width / 2},{cam.height / 2},0"
    ext = pycolmap.FeatureExtractionOptions()
    ext.num_threads = THREADS
    ext.use_gpu = False
    ext.sift.max_num_features = FEATURES_PER_PHOTO
    t = time.time()
    pycolmap.extract_features(db, image_dir, camera_mode=pycolmap.CameraMode.SINGLE, reader_options=reader,
                              extraction_options=ext, device=pycolmap.Device.cpu)
    times["features"] = time.time() - t
    log(f"features: {times['features']:.1f} s")
    match = pycolmap.FeatureMatchingOptions()
    match.num_threads = THREADS
    match.use_gpu = False
    t = time.time()
    pycolmap.match_exhaustive(db, matching_options=match, device=pycolmap.Device.cpu)
    times["matching"] = time.time() - t
    log(f"matching: {times['matching']:.1f} s")
    opts = pycolmap.IncrementalPipelineOptions()
    opts.num_threads = THREADS
    if cam is not None:
        opts.ba_refine_focal_length = False
        opts.ba_refine_extra_params = False
    t = time.time()
    models = pycolmap.incremental_mapping(db, image_dir, out, options=opts)
    times["mapping"] = time.time() - t
    log(f"mapping: {times['mapping']:.1f} s, {len(models)} model(s)")
    best = max(models.values(), key=lambda r: r.num_reg_images()) if models else None
    return {"reconstruction": best, "times_s": {k: round(v, 1) for k, v in times.items()}, "models": len(models)}


def camera_centres(rec) -> dict[str, np.ndarray]:
    """Photo name -> camera centre in the reconstruction's own frame."""
    out = {}
    for img in rec.images.values():
        if img.has_pose:
            out[img.name] = np.asarray(img.projection_center(), dtype=float)
    return out


def points_xyz(rec, max_error_px: float = 2.0, min_track: int = 3) -> np.ndarray:
    """(N, 3) triangulated points seen in at least `min_track` photos with a small reprojection error."""
    pts = [p.xyz for p in rec.points3D.values() if p.error <= max_error_px and p.track.length() >= min_track]
    return np.asarray(pts, dtype=float).reshape(-1, 3)


def height_grid(xyz: np.ndarray, x0: float, y0: float, nx: int, ny: int, cell: float) -> np.ndarray:
    """Median point height per cell (NaN = no points). Rows = y (south first), like Terrain."""
    grid = np.full((ny, nx), np.nan)
    ix = np.floor((xyz[:, 0] - x0) / cell + 0.5).astype(int)
    iy = np.floor((xyz[:, 1] - y0) / cell + 0.5).astype(int)
    ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
    order = np.lexsort((xyz[ok, 2], iy[ok] * nx + ix[ok]))
    keys, z = (iy[ok] * nx + ix[ok])[order], xyz[ok, 2][order]
    starts = np.flatnonzero(np.r_[True, keys[1:] != keys[:-1]])
    ends = np.r_[starts[1:], len(keys)]
    for s, e in zip(starts, ends):
        grid.flat[keys[s]] = z[(s + e - 1) // 2]
    return grid


def fill_holes(grid: np.ndarray) -> np.ndarray:
    """Fill NaN cells from their neighbours, growing inwards (nearest-ish). Fine for small gaps."""
    g = grid.copy()
    for _ in range(max(g.shape)):
        nan = np.isnan(g)
        if not nan.any():
            break
        pad = np.pad(g, 1, constant_values=np.nan)
        nb = np.stack([pad[:-2, 1:-1], pad[2:, 1:-1], pad[1:-1, :-2], pad[1:-1, 2:]])
        cnt = (~np.isnan(nb)).sum(0)
        avg = np.where(cnt > 0, np.nansum(nb, 0) / np.maximum(cnt, 1), np.nan)
        g = np.where(nan & (cnt > 0), avg, g)
    return np.nan_to_num(g)


def survey_and_map(terrain: Terrain | None = None, centre=(40.0, -5.0), size_m=(90.0, 70.0), alt_m: float = 40.0,
                   front_overlap: float = 0.75, side_overlap: float = 0.6, gps_sigma_m: float = 1.0,
                   calibrated: bool = True, seed: int = 0, keep_dir: Path | None = None, log=lambda *_: None) -> dict:
    """The whole thing on the made-up hills (or any Terrain): plan, photograph, COLMAP, align to the GPS tags, grade."""
    terrain = terrain or terrain_mod.hills()
    positions = plan_survey(centre, size_m, alt_m, front_overlap, side_overlap)
    if len(positions) > MAX_PHOTOS:
        raise ValueError(f"That survey needs {len(positions)} photos; the limit here is {MAX_PHOTOS} "
                         "(fly higher or ask for less overlap).")
    work = Path(tempfile.mkdtemp(prefix="dronelab-sfm-"))
    try:
        t = time.time()
        photos = take_photos(terrain, positions, alt_m, work / "images", gps_sigma_m, seed)
        t_render = time.time() - t
        log(f"{len(photos)} photos rendered in {t_render:.1f} s")
        res = run_colmap(work / "images", work, PHOTO_CAMERA if calibrated else None, log=log)
        rec = res["reconstruction"]
        out = {"photos": len(photos), "times_s": {"photos": round(t_render, 1), **res["times_s"]},
               "registered": 0, "models": res["models"], "positions": positions, "alt_m": alt_m,
               "photo_list": photos}
        if rec is None or rec.num_reg_images() < 3:
            out["error"] = "COLMAP couldn't put the photos together (too little overlap or texture)."
            return out
        centres = camera_centres(rec)
        by_name = {p.name: p for p in photos}
        names = sorted(centres)
        src = np.array([centres[n] for n in names])
        tags = np.array([by_name[n].geotag_m for n in names])
        truth = np.array([by_name[n].pos_m for n in names])
        s, R, tr = umeyama(src, tags)
        placed = (s * (R @ src.T)).T + tr
        xyz = (s * (R @ points_xyz(rec).T)).T + tr
        err_z = xyz[:, 2] - terrain_heights(terrain, xyz[:, 0], xyz[:, 1])
        cam = next(iter(rec.cameras.values()))
        x0, y0 = centre[0] - size_m[0] / 2, centre[1] - size_m[1] / 2
        nx, ny = int(size_m[0] / GRID_CELL_M) + 1, int(size_m[1] / GRID_CELL_M) + 1
        grid = height_grid(xyz, x0, y0, nx, ny, GRID_CELL_M)
        gx, gy = np.meshgrid(x0 + np.arange(nx) * GRID_CELL_M, y0 + np.arange(ny) * GRID_CELL_M)
        true_grid = terrain_heights(terrain, gx, gy)
        covered = ~np.isnan(grid)
        grid_err = np.abs(grid - true_grid)[covered]
        out.update({
            "registered": len(names),
            "points": len(xyz),
            "focal_px": round(float(cam.params[0]), 1), "true_focal_px": round(PHOTO_CAMERA.focal_px, 1),
            "scale": s,
            "tag_error_m": round(float(np.mean(np.linalg.norm(tags - truth, axis=1))), 2),
            "placed_error_m": round(float(np.mean(np.linalg.norm(placed - truth, axis=1))), 2),
            "height_bias_m": round(float(np.median(err_z)), 2),
            "height_err_m": round(float(np.median(np.abs(err_z - np.median(err_z)))), 2),
            "height_rms_m": round(float(np.sqrt(np.mean(np.clip(err_z, -20, 20) ** 2))), 2),
            "grid_err_m": round(float(np.median(grid_err)), 2) if len(grid_err) else None,
            "grid_coverage": round(float(covered.mean()), 3),
            "grid": grid, "true_grid": true_grid, "grid_origin": (x0, y0), "cell_m": GRID_CELL_M,
            "placed": {n: placed[i] for i, n in enumerate(names)}, "xyz": xyz,
        })
        if keep_dir is not None:
            keep_dir.mkdir(parents=True, exist_ok=True)
            shutil.copytree(work / "images", keep_dir / "images", dirs_exist_ok=True)
        return out
    finally:
        shutil.rmtree(work, ignore_errors=True)


def save_as_terrain(result: dict, terrain_id: str = "photomap", title: str = "Mapped from survey photos") -> Path:
    """Write the reconstructed height grid as a DroneLab terrain (data/terrain/<id>/), so it shows up in the
    terrain list. Cells COLMAP saw nothing in are filled from their neighbours."""
    import json
    grid = fill_holes(result["grid"]).astype(np.float32)
    folder = terrain_mod.TERRAIN_DIR / terrain_id
    folder.mkdir(parents=True, exist_ok=True)
    np.save(folder / "heights.npy", grid)
    x0, y0 = result["grid_origin"]
    (folder / "meta.json").write_text(json.dumps({
        "title": title, "x_min_m": x0, "y_min_m": y0, "cell_m": result["cell_m"],
        "attribution": "", "info": {"note": f"Built by COLMAP from {result['registered']} simulated survey photos. "
                                            f"Median height error {result['grid_err_m']} m.", "source": "photogrammetry"},
    }, indent=1))
    return folder


def write_ply(xyz: np.ndarray, path: Path) -> None:
    lines = ["ply", "format ascii 1.0", f"element vertex {len(xyz)}", "property float x", "property float y",
             "property float z", "end_header"] + [f"{p[0]:.3f} {p[1]:.3f} {p[2]:.3f}" for p in xyz]
    path.write_text("\n".join(lines) + "\n")


def main(argv: list[str] | None = None) -> int:
    import argparse
    ap = argparse.ArgumentParser(description="Photogrammetry with COLMAP: simulated survey or your own photos.")
    ap.add_argument("--photos", type=Path, help="a folder of your own photos (JPG/PNG): writes a point cloud")
    ap.add_argument("--alt", type=float, default=40.0)
    ap.add_argument("--gps", type=float, default=1.0, help="GPS error of each photo tag (m, 1 sigma)")
    ap.add_argument("--save-terrain", action="store_true", help="save the simulated result as terrain 'photomap'")
    a = ap.parse_args(argv)
    if a.photos:
        work = Path(tempfile.mkdtemp(prefix="dronelab-sfm-"))
        res = run_colmap(a.photos, work)
        rec = res["reconstruction"]
        if rec is None:
            print("COLMAP couldn't build a model from these photos.")
            return 1
        out = a.photos / "dronelab_points.ply"
        write_ply(points_xyz(rec), out)
        print(f"{rec.num_reg_images()} photos placed, {len(rec.points3D)} points -> {out}")
        return 0
    r = survey_and_map(alt_m=a.alt, gps_sigma_m=a.gps, log=print)
    for k in ("photos", "registered", "points", "focal_px", "true_focal_px", "tag_error_m", "placed_error_m",
              "height_bias_m", "height_err_m", "grid_err_m", "grid_coverage", "times_s", "error"):
        if k in r:
            print(f"{k}: {r[k]}")
    if a.save_terrain and "grid" in r:
        print("saved", save_as_terrain(r))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
