"""🗺 World map stars and 🪙 the wallet + hangar shop."""

import json

import pytest
from fastapi.testclient import TestClient

from backend.games import chase, delivery, race, trail, wallet, worlds


@pytest.fixture(autouse=True)
def game_files(tmp_path, monkeypatch):
    """Every game's saved results in a temp folder (empty = a new player)."""
    files = {"race": tmp_path / "race.json", "chase": tmp_path / "chase.json", "trail": tmp_path / "trail.json",
             "delivery": tmp_path / "delivery.json"}
    monkeypatch.setattr(race, "BEST_TIMES_FILE", files["race"])
    monkeypatch.setattr(chase, "BEST_FILE", files["chase"])
    monkeypatch.setattr(trail, "PROGRESS_FILE", files["trail"])
    monkeypatch.setattr(delivery, "BEST_FILE", files["delivery"])
    return files


def test_race_stars_come_from_the_time():
    two, three = race.TRACKS["first_flight"]["stars_s"]
    assert race.stars_for("first_flight", None) == 0
    assert race.stars_for("first_flight", 60.0) == 1  # finishing at all
    assert race.stars_for("first_flight", two) == 2
    assert race.stars_for("first_flight", three - 0.1) == 3
    assert race.stars_text("first_flight", 1).startswith("⭐☆☆ (⭐⭐ under")


def test_every_track_has_star_times_a_careful_flight_can_reach():
    for tid in race.HAND_TRACKS:
        two, three = race.TRACKS[tid]["stars_s"]
        assert 0 < three < two, tid


def test_a_new_player_sees_world_1_open_and_the_rest_locked():
    b = worlds.board()
    assert b["stars"] == 0 and b["max"] == 3 * sum(len(w.levels) for w in worlds.WORLDS)
    assert [w["open"] for w in b["worlds"]] == [True] + [False] * (len(worlds.WORLDS) - 1)
    assert b["next_world"]["number"] == 2
    first = b["worlds"][0]["levels"][0]
    assert first["start"] == {"cmd": "race", "track": "flight_school"} and first["stars"] == 0
    trail_levels = next(w for w in b["worlds"] if w["id"] == "trail")["levels"]
    assert [lv["locked"] for lv in trail_levels] == [False] + [True] * (len(trail.CHAPTERS) - 1)  # the trail's own order


def test_stars_from_every_game_add_up_and_open_worlds(game_files):
    game_files["race"].write_text(json.dumps({"flight_school": 10.0, "first_flight": 11.0, "up_and_down": 99.0}))  # 3 + 2 + 1
    b = worlds.board()
    assert b["stars"] == 6 and b["worlds"][1]["open"] and not b["worlds"][2]["open"]  # rings need 4, chase 8
    game_files["chase"].write_text(json.dumps({"car": 72.0}))  # 2 stars (50 / 70 / 85 %)
    game_files["delivery"].write_text(json.dumps({"score": 40, "delivered": 3}))  # 2 stars (1 / 3 / 5)
    trail.save_progress({"unlocked": 2, "stars": {"gate_road": 3}, "best_s": {"gate_road": 150.0}})
    b = worlds.board()
    assert b["stars"] == 6 + 2 + 2 + 3
    assert all(w["open"] for w in b["worlds"])  # 13 >= 12 for the trail; deliveries already have a star
    assert worlds.total_stars() == 13
    assert worlds.open_worlds(13)[-1].startswith("World 4")


def test_a_world_with_a_star_never_locks_again(game_files):
    game_files["chase"].write_text(json.dumps({"walker": 55.0}))  # 1 star, total 1 < 8
    chase_world = next(w for w in worlds.board()["worlds"] if w["id"] == "chase")
    assert chase_world["open"] and chase_world["stars"] == 1


def test_wallet_pays_coins_landmark_stars_once_and_new_map_stars_once():
    assert wallet.collect("c1_2_0", 1) == 1 and wallet.collect("c1_2_0", 1) == 1  # coins come back with the world
    assert wallet.collect("star_windmill", 10) == 10 and wallet.collect("star_windmill", 10) == 0
    assert wallet.pay_stars(3) == 3 * wallet.STAR_COINS
    assert wallet.pay_stars(3) == 0 and wallet.pay_stars(2) == 0  # never twice, never taken back
    assert wallet.pay_stars(4) == wallet.STAR_COINS
    assert wallet.coins() == 2 + 10 + 4 * wallet.STAR_COINS


def test_shop_buy_and_wear():
    s = wallet.shop()
    assert s["coins"] == 0 and s["wear"] == wallet.DEFAULT_WEAR
    assert all(i["owned"] for i in s["items"] if i["price"] == 0)
    with pytest.raises(ValueError, match="costs"):
        wallet.buy("hat_crown")
    with pytest.raises(ValueError, match="Buy the"):
        wallet.wear("hat_crown")
    wallet.pay_stars(5)  # 50 coins
    s = wallet.buy("hat_party")  # 30
    assert s["coins"] == 20 and s["wear"]["hat"] == "hat_party"
    with pytest.raises(ValueError, match="already"):
        wallet.buy("hat_party")
    assert wallet.wear("hat_none")["wear"]["hat"] == "hat_none"
    assert wallet.wear("hat_party")["wear"]["hat"] == "hat_party"  # yours to put back on, no charge
    assert wallet.coins() == 20


def test_a_broken_wallet_file_starts_fresh(_wallet_in_tmp):
    _wallet_in_tmp.write_text("{not json")
    assert wallet.coins() == 0
    _wallet_in_tmp.write_text(json.dumps({"coins": 5, "owned": ["nope", "hat_cap"], "wear": {"hat": "hat_crown"}}))
    w = wallet.load()
    assert w["owned"] == ["hat_cap"] and w["wear"]["hat"] == "hat_none"  # can't wear what you don't own


def test_api_map_and_shop():
    from backend.api import app

    c = TestClient(app)
    assert c.get("/api/play/map").json()["worlds"][0]["title"] == "Flight school"
    assert c.post("/api/play/shop/buy", json={"item": "paint_gold"}).status_code == 400  # no coins yet
    wallet.pay_stars(10)
    r = c.post("/api/play/shop/buy", json={"item": "paint_gold"}).json()
    assert r["wear"]["paint"] == "paint_gold" and r["coins"] == 40
    assert c.get("/api/play/shop").json()["coins"] == 40


def test_live_sim_pays_for_a_new_star():
    from backend.autonomy.live import MissionSim
    from backend.sim.config import get_preset

    rt = MissionSim(get_preset("basic"))
    rt._check_stars()  # first look: 0 stars
    race.save_best_time("first_flight", 5.0)  # a 3-star lap
    rt._stars_next_check = 0.0  # due for the next check
    rt.advance(0.02)
    assert rt.purse == {"coins": 3 * wallet.STAR_COINS, "stars": 3}
    assert any("+30 coins for 3 new ⭐" in n for n in rt.notices)
    assert rt.snapshot()["purse"]["coins"] == 30
