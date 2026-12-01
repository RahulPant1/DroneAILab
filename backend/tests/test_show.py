"""✨ Drone light show (backend/swarm/show.py): pictures, the Hungarian algorithm, and collision-free moves."""

from __future__ import annotations

import itertools

import numpy as np
import pytest

from backend.swarm import show as S


def test_hungarian_finds_the_cheapest_matching():
    rng = np.random.default_rng(0)
    for _ in range(10):
        c = rng.random((6, 6))
        a = S.hungarian(c)
        best = min(sum(c[i, p[i]] for i in range(6)) for p in itertools.permutations(range(6)))
        assert c[np.arange(6), a].sum() == pytest.approx(best)
        assert sorted(a) == list(range(6))


@pytest.mark.parametrize("kind,extra", [("heart", {}), ("star", {}), ("smiley", {}), ("text", {"text": "Hi!"}),
                                        ("drawing", {"drawing": [[[0.1, 0.1], [0.9, 0.9]], [[0.1, 0.9], [0.9, 0.1]]]})])
def test_pictures_have_n_spots_kept_apart(kind, extra):
    p = S.picture(kind, 30, **extra)
    assert p.spots.shape == (30, 3) and len(p.colours) == 30 and not np.isnan(p.spots).any()
    d = np.linalg.norm(p.spots[:, None] - p.spots[None], axis=-1) + np.eye(30) * 1e9
    assert d.min() > S.MIN_SPOT_GAP_M * 0.9


def test_smart_assignment_never_collides_greedy_does():
    prog = S.build_program([{"kind": "heart"}, {"kind": "star"}, {"kind": "text", "text": "HI"}], 30)
    results = {}
    for method in ("hungarian", "greedy"):
        sh = S.Show(30, prog, method, seed=1)
        while not sh.done:
            sh.step(0.02)
        results[method] = sh
    smart, greedy = results["hungarian"], results["greedy"]
    assert len(smart.collisions) == 0 and smart.min_sep_m > 2 * S.COLLIDE_M
    assert min(m.closest_planned_m for m in smart.moves) >= S.MIN_SPOT_GAP_M * 0.9  # CAPT: never closer than the spots
    assert len(greedy.collisions) > 0


def test_text_is_cleaned_and_checked():
    assert S.clean_text("hi <3") == "HI ♥"
    with pytest.raises(ValueError):
        S.clean_text("@@@")


def test_live_show_and_voice():
    from backend.autonomy.live import MissionSim
    from backend.sim.config import get_preset
    from backend.voice.commands import check, quick_parse, to_messages
    m = MissionSim(get_preset("basic"))
    a = check(quick_parse("start a light show")[0], {"flying": False, "wingmen": 0, "scene": "x", "course": None, "race": None})
    msg = to_messages(a, m)[0]
    assert "Light show" in m.command(msg["cmd"], **{k: v for k, v in msg.items() if k != "cmd"})
    for _ in range(100):
        m.advance(0.05)
    snap = m.snapshot()["show"]
    assert snap["n"] == 25 and len(snap["pos"]) == 25 and snap["collisions"] == 0
    m.command("show", action="stop")
    assert m.snapshot()["show"] is None
