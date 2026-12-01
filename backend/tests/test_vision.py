"""📷 Vision: the ray-casting camera (exact depth), the depth-scaling maths, photogrammetry's alignment and grids.
Tests that need the real models are skipped when the model / pycolmap aren't installed (CI doesn't have them)."""

from __future__ import annotations

import math

import numpy as np
import pytest

from backend.autonomy.world import Box
from backend.terrain_fetch import decode_png
from backend.vision import depth as D
from backend.vision import photogrammetry as P
from backend.vision.render import Camera, encode_png, flat_ground_depth, look_rotation, render, resize, to_uint8

CAM = Camera(64, 48, 70.0)


def test_look_rotation_axes():
    R = look_rotation(0.0, 0.0)  # level, facing east
    np.testing.assert_allclose(R[:, 2], [1, 0, 0], atol=1e-12)   # forward = east
    np.testing.assert_allclose(R[:, 0], [0, -1, 0], atol=1e-12)  # right = south
    np.testing.assert_allclose(R[:, 1], [0, 0, -1], atol=1e-12)  # down = down
    N = look_rotation(math.pi / 2, -math.pi / 2)  # straight down, heading north
    np.testing.assert_allclose(N[:, 2], [0, 0, -1], atol=1e-12)
    np.testing.assert_allclose(-N[:, 1], [0, 1, 0], atol=1e-12)  # top of the picture = heading
    assert np.linalg.det(R) == pytest.approx(1.0)


def test_render_depth_is_exact_for_ground_and_a_wall():
    R = look_rotation(0.0, math.radians(-10))
    shot = render(CAM, (0, 0, 1.5), R)
    flat = flat_ground_depth(CAM, R, 1.5)
    below = np.isfinite(flat)
    np.testing.assert_allclose(shot["depth_m"][below], flat[below], rtol=1e-9)
    assert (shot["kind"][~below] == 0).all()  # above the horizon: sky
    wall = Box(5.0, 5.5, -20, 20, 4.0)
    shot = render(CAM, (0, 0, 1.5), look_rotation(0.0, 0.0), [wall])
    centre = shot["depth_m"][CAM.height // 2 - 1: CAM.height // 2 + 1, CAM.width // 2 - 1: CAM.width // 2 + 1]
    np.testing.assert_allclose(centre, 5.0, atol=1e-9)  # depth along the optical axis, flat wall = 5 m everywhere
    assert (shot["kind"][CAM.height // 2] == 2).all()


def test_png_roundtrip_and_resize():
    img = (np.random.default_rng(0).random((10, 13, 3)) * 255).astype(np.uint8)
    np.testing.assert_array_equal(decode_png(encode_png(img)), img)
    a = np.arange(12.0).reshape(3, 4)
    assert resize(a, 3, 4) == pytest.approx(a)
    assert resize(np.ones((5, 7, 3)), 14, 28).shape == (14, 28, 3)


def test_disparity_fit_recovers_scale_and_shift_and_ignores_a_wall():
    R = look_rotation(0.0, math.radians(-15))
    cam = Camera(80, 60, 70.0)
    flat = flat_ground_depth(cam, R, 1.5)
    shot = render(cam, (0, 0, 1.5), R, [Box(4.0, 4.3, 0.0, 3.0, 4.0)])  # a wall covering the left part
    a, b = 7.0, -0.4
    disp = np.where(np.isfinite(shot["depth_m"]), a / shot["depth_m"] + b, b)  # a "perfect network"
    fit = D.fit_disparity(disp, flat, D.ground_mask(flat))
    assert fit == pytest.approx((a, b), rel=1e-3, abs=1e-3)
    cal = D.ground_calibrate(disp, flat)
    assert cal["ok"]
    z = D.to_metres(disp, cal["a"], cal["b"])
    valid = np.isfinite(shot["depth_m"])
    assert D.errors(z, shot["depth_m"], valid)["abs_rel"] < 1e-3
    ahead = D.obstacle_ahead(z, flat, band=1.0)
    assert ahead == pytest.approx(D.obstacle_ahead(shot["depth_m"], flat, band=1.0), abs=0.03)
    assert 3.5 < ahead < 4.0  # depth along the tilted optical axis: a bit less than the 4 m to the wall's face


def test_ground_calibration_refuses_when_a_wall_fills_the_view():
    R = look_rotation(0.0, math.radians(-10))
    cam = Camera(80, 60, 70.0)
    shot = render(cam, (0, 0, 1.5), R, [Box(0.6, 0.8, -10, 10, 4.0)])  # 0.6 m away: no ground in view
    disp = np.where(np.isfinite(shot["depth_m"]), 3.0 / shot["depth_m"], 0.0)
    disp = disp * (1 + 0.05 * np.sin(np.arange(disp.size)).reshape(disp.shape))  # a bit of texture in the guess
    flat = flat_ground_depth(cam, R, 1.5)
    cal = D.ground_calibrate(disp, flat)
    assert not cal["ok"]


def test_umeyama_recovers_a_similarity():
    rng = np.random.default_rng(1)
    src = rng.normal(size=(20, 3))
    th = 0.7
    Rz = np.array([[math.cos(th), -math.sin(th), 0], [math.sin(th), math.cos(th), 0], [0, 0, 1]])
    dst = 3.5 * src @ Rz.T + np.array([10, -4, 2])
    s, R, t = P.umeyama(src, dst)
    assert s == pytest.approx(3.5)
    np.testing.assert_allclose(R, Rz, atol=1e-9)
    np.testing.assert_allclose(t, [10, -4, 2], atol=1e-9)


def test_height_grid_median_and_fill():
    xyz = np.array([[0.1, 0.0, 1.0], [0.0, 0.1, 3.0], [-0.1, 0.0, 2.0], [4.0, 0.0, 7.0]])
    g = P.height_grid(xyz, 0.0, 0.0, 3, 1, 2.0)
    assert g[0, 0] == 2.0 and math.isnan(g[0, 1]) and g[0, 2] == 7.0
    filled = P.fill_holes(g)
    assert filled[0, 1] == pytest.approx(4.5)


def test_survey_plan_spacing():
    pos = P.plan_survey((0, 0), (90, 70), 40, 0.75, 0.6)
    ys = sorted({round(p[1], 6) for p in pos})
    hw = 40 * math.tan(math.radians(35))
    assert (ys[1] - ys[0]) <= 2 * hw * 0.4 + 1e-9  # side overlap at least 60 %
    line = [p for p in pos if round(p[1], 6) == ys[0]]
    assert abs(line[1][0] - line[0][0]) <= 2 * hw * 0.75 * 0.25 + 1e-9  # forward overlap at least 75 %
    assert {p[2] for p in pos} == {0.0, math.pi}  # lines alternate direction


needs_model = pytest.mark.skipif(not D.available()[0], reason="Depth Anything model / onnxruntime not installed")
needs_colmap = pytest.mark.skipif(not P.available()[0], reason="pycolmap not installed")


@needs_model
def test_depth_anything_on_a_forest_view():
    from backend.autonomy.explore import WORLDS
    cam = Camera(160, 120, 70.0)
    R = look_rotation(math.radians(45), math.radians(-10))
    shot = render(cam, (2.0, 2.0, 1.5), R, WORLDS["forest"].walls, seed=1)
    disp = D.predict(shot["rgb"])
    assert disp.shape == (120, 160)
    cal = D.ground_calibrate(disp, flat_ground_depth(cam, R, 1.5))
    assert cal["ok"]
    valid = np.isfinite(shot["depth_m"]) & (shot["depth_m"] < 60)
    assert D.errors(D.to_metres(disp, cal["a"], cal["b"]), shot["depth_m"], valid)["abs_rel"] < 0.2


@needs_model
def test_photo_depth_api_checks_sizes():
    from fastapi.testclient import TestClient

    from backend import api
    c = TestClient(api.app)
    assert c.get("/api/vision/status").json()["depth"]["available"]
    img = to_uint8(np.random.default_rng(0).random((32, 48, 3)))
    r = c.post("/api/vision/depth?w=48&h=32", content=img.tobytes())
    assert r.status_code == 200 and r.json()["w"] == 48
    assert c.post("/api/vision/depth?w=48&h=33", content=img.tobytes()).status_code == 400


@needs_colmap
def test_small_survey_maps_the_hills(tmp_path, monkeypatch):
    from backend.sim import terrain as terrain_mod
    monkeypatch.setattr(terrain_mod, "TERRAIN_DIR", tmp_path)
    r = P.survey_and_map(centre=(40.0, -5.0), size_m=(40.0, 30.0), alt_m=40.0, front_overlap=0.7, side_overlap=0.5,
                         gps_sigma_m=0.5, seed=0)
    assert r["registered"] == r["photos"] >= 6
    assert r["placed_error_m"] < r["tag_error_m"]
    assert r["grid_err_m"] < 1.0
    folder = P.save_as_terrain(r)
    assert terrain_mod.load(folder.name).heights_m.shape == r["grid"].shape
