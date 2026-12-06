"""🎮 Play's game layer: ⭐ stars / 🪙 coins / 🪪 licences, ✨ effects, instant retry, 💡 why cards, 🧩 code and 🔧 fix levels.

Part of MissionSim (live/core.py): these methods use its state (self.sim, self.pilot, ...).
"""

from __future__ import annotations

import math
import time

from backend.games import trail as trailmod
from backend.games import coding as codingmod
from backend.games import repair as repairmod
from backend.games import wallet as walletmod
from backend.games import why as whymod
from backend.games import worlds as worldsmod
from backend.sim.control import CascadedController
from backend.sim.physics import State

from ..world import clearance_m

from .consts import RETRY_AFTER_S, SAFE_SPOT_EVERY_S, STARS_CHECK_S


class PlayMixin:
    """🎮 Play's game layer: ⭐ stars / 🪙 coins / 🪪 licences, ✨ effects, instant retry, 💡 why cards, 🧩 code and 🔧 fix levels."""

    def _check_stars(self) -> None:
        """🗺 Every STARS_CHECK_S: new ⭐ on the world map (from any game's saved results) pay 🪙, and a world
        that just opened is announced. Reads a few small JSON files, so not every step."""
        self._stars_next_check = time.monotonic() + STARS_CHECK_S
        try:
            total = worldsmod.total_stars()
            paid = walletmod.pay_stars(total)
            self.purse = {"coins": walletmod.coins(), "stars": total}
        except Exception:  # noqa: BLE001 — a bad save file must never stop the sim
            return
        before, self._stars_seen = self._stars_seen, total
        if before is None:  # first look since the server started: remember what's already earned, quietly
            try:
                walletmod.new_licences([lic["id"] for lic in worldsmod.licences() if lic["earned"]])
            except Exception:  # noqa: BLE001
                pass
            return
        if total <= before:
            return
        said = [f"🪙 +{paid} coins for {total - before} new ⭐ (you have {self.purse['coins']} 🪙)."] if paid else []
        for title in worldsmod.open_worlds(total)[len(worldsmod.open_worlds(before)):]:
            said.append(f"🔓 {title} is open! Find it on the 🗺 world map.")
            self._emit("best", self.state.pos_m)
        try:
            lics = {lic["id"]: lic for lic in worldsmod.licences()}
            for lid in walletmod.new_licences([i for i, lic in lics.items() if lic["earned"]]):
                said.append(f"🪪 You earned your {lics[lid]['icon']} {lics[lid]['title']} licence!")
                self._emit("best", self.state.pos_m)
        except Exception:  # noqa: BLE001 — a bad save file must never stop the sim
            pass
        if said:
            self.notices += said
            self.pilot.message = " ".join(said)  # Play's big message line

    # ---- 🎮 Play: instant retry and ✨ effect events ----

    def _emit(self, kind: str, pos, quiet: bool = False) -> None:
        """An effect for the 3D view at a place: coin | star | ring | crash | splash | finish | best | respawn.
        quiet = the game already plays its own sound for it."""
        self._fx_n += 1
        x, y, z = (float(v) for v in pos)
        self.fx.append([self._fx_n, kind, round(x, 2), round(y, 2), round(z, 2), quiet])

    def _remember_safe_spot(self, s: State) -> None:
        """Every SAFE_SPOT_EVERY_S while flying (not crashed): where it was, for a retry after a crash."""
        if s.time_s < self._safe_next_s or s.pos_m[2] < 0.5:
            return
        self._safe_next_s = s.time_s + SAFE_SPOT_EVERY_S
        self._safe_spots.append((s.time_s, float(s.pos_m[0]), float(s.pos_m[1]), float(s.euler_rad()[2])))

    def _crashed(self, s: State, kind: str) -> None:
        """A crash: a puff (or a splash) for the 3D view, and with auto_retry a quick restart at a safe spot.
        The trail has its own checkpoints and respawn, and a mission's crash is the autopilot's result to look at."""
        self._emit(kind, s.pos_m, quiet=self.trail is not None)
        if self.auto_retry and self.trail is None and self.follower is None:
            self._retry_at_s = s.time_s + RETRY_AFTER_S
            self._retry_pose = self._safe_pose(s)
            v = self._last_vel
            self._set_why(whymod.crash_card(kind, float(math.hypot(v[0], v[1])), float(-v[2])))

    def _safe_pose(self, s: State) -> tuple[float, float, float] | None:
        """A clear spot on the ground where it flew a few seconds before the crash (None = the usual start)."""
        for t, x, y, yaw in reversed(self._safe_spots):
            if s.time_s - t < 2.0 or math.hypot(x - s.pos_m[0], y - s.pos_m[1]) < 3.0:
                continue  # too close to the crash, in time or in space
            if self.openworld:
                x, y = trailmod.clear_spot(x, y)
            elif self.mission and clearance_m(self.mission.obstacles, x, y, 0.3) < 0.6:
                continue  # it flew over this box: the ground below isn't clear
            return x, y, yaw
        return None

    def _retry_now(self) -> None:
        keep = list(self.notices)  # a reset clears the message list: keep the crash message
        pose = self._retry_pose
        self.travel = None
        self.reset()  # start_state() puts it at the safe spot
        self.notices = keep + self.notices
        msg = "↺ Back at a safe spot. Take off again!"
        self.notices.append(msg)
        self.pilot.message = msg
        self._emit("respawn", self.state.pos_m if pose is None else (pose[0], pose[1], self.state.pos_m[2]))

    # ---- 💡 why cards, 🧩 code the drone, 🔧 fix the drone ----

    def _set_why(self, card: dict) -> None:
        self._why_n += 1
        self.why = {**card, "n": self._why_n}

    def code_command(self, action: str, level=None, program=None) -> str:
        """start {level} | run {program} | stop."""
        if action == "start":
            lv = codingmod.BY_ID.get(str(level))
            if lv is None:
                raise ValueError(f"Unknown code level '{level}'. Choose one of: {', '.join(codingmod.BY_ID)}.")
            self.load_race(lv.track)  # its rings and pad (this also ends any other game)
            self.code = codingmod.CodeGame(lv.id)
            msg = f"🧩 {lv.title}: {lv.goal} {lv.hint}"
            self.pilot.message = msg
            return msg
        if self.code is None:
            raise ValueError("Start a 🧩 code level first (on the 🗺 world map).")
        if action == "run":
            prog = codingmod.check_program(program)  # a bad program is refused before anything moves
            self.reset()  # back on the start pad, the race restarted
            _, _, yaw = self.state.euler_rad()
            msg = self.code.start(prog, (float(self.state.pos_m[0]), float(self.state.pos_m[1])), yaw)
            self.pilot.message = msg
            return msg
        if action == "stop":
            run = self.code.run
            if run is not None and run.status == "running":
                run.status, run.message = "stopped", "⏹ Stopped."
            if self.pilot.mode in ("takeoff", "hover"):
                self.pilot.hover(self.sim.estimate)
            return "⏹ Program stopped."
        raise ValueError("Code: start, run or stop.")

    def fix_command(self, action: str, level=None, value=None) -> str:
        """start {level} | set {value} | test."""
        if action == "start":
            lv = repairmod.BY_ID.get(str(level))
            if lv is None:
                raise ValueError(f"Unknown fix-it level '{level}'. Choose one of: {', '.join(repairmod.BY_ID)}.")
            self.load_course(None)  # an empty field (this also ends any other game)
            self.repair = repairmod.RepairGame(lv.id)
            if lv.wind_m_s:
                self.set_wind(lv.wind_m_s, 90.0, 0.0)  # blowing toward north
            self.reset()  # with the broken controller
            msg = f"{lv.icon} {lv.title}: {lv.story} Move the slider, then press 🧪 Test flight."
            self.pilot.message = msg
            return msg
        rp = self.repair
        if rp is None:
            raise ValueError("Start a 🔧 fix-it level first (on the 🗺 world map).")
        if action == "set":
            msg = rp.set_value(value)
            self._apply_repair()  # at once, even in the air: you can feel the change
            return msg
        if action == "test":
            if rp.phase in ("takeoff", "move"):
                return "A test flight is already going."
            self.reset()
            rp.start_test(self.state.time_s)
            self.pilot.takeoff(self.sim.estimate, repairmod.TEST_ALT_M)
            msg = "🧪 Test flight: take off, fly to the target, hold still for 8 s."
            self.pilot.message = msg
            return msg
        raise ValueError("Fix: start, set or test.")

    def _apply_repair(self) -> None:
        """The controller with the level's one wrong (or fixed) setting; the parcel the controller isn't told about."""
        rp = self.repair
        self.sim.controller = CascadedController(repairmod.controller_config(self.config, rp.level, rp.value))
        self.sim.physics.set_payload(rp.level.payload_kg)

    def _update_lessons(self, s: State) -> None:
        """50 Hz: a running program drives the pilot; a test flight takes off, flies, holds and is judged."""
        t, est = s.time_s, self.sim.estimate
        cg = self.code
        if cg is not None and cg.run is not None:
            run = cg.run
            if run.status == "running":
                msg = run.update(t, self.pilot, est, s)
                if msg:
                    self.notices.append(msg)
                    self.pilot.message = msg
            if run.status in ("done", "error") and cg.result is None:
                r = self.race
                finished = r is not None and r.finish_s is not None
                missed = (r.next_ring + 1) if r is not None and r.next_ring < len(r.rings) else None
                res = cg.finish(finished, missed)
                if run.status == "error":
                    self._set_why({"icon": "🐞", "title": "A bug! (every programmer gets them)", "lesson": "",
                                   "text": f"{run.message.lstrip('⚠ ')} Computers do exactly what the program says, "
                                           "not what we meant.", "try": "Fix that block and press ▶ Run again."})
                else:
                    self._set_why(whymod.code_card(res, cg.level.title))
                stars = "⭐" * res["stars"]
                msg = (f"🧩 Solved with {res['blocks']} blocks! {stars}" if finished else
                       "🧩 Not quite: " + ("a step went wrong." if run.status == "error" else
                                           f"it missed {'ring ' + str(missed) if missed else 'the pad'}."))
                self.notices.append(msg)
                self.pilot.message = msg
        rp = self.repair
        if rp is None:
            return
        if rp.phase == "takeoff":
            waited = t - rp.t0
            up = s.pos_m[2] > 0.3
            if (abs(s.pos_m[2] - repairmod.TEST_ALT_M) < 0.15 and waited > 3.0) or (waited > 6.0 and up):
                rp.phase, rp.t0 = "move", t
                tx, ty = rp.level.target
                self.pilot.set_target(tx, ty, repairmod.TEST_ALT_M)
            elif waited > repairmod.TAKEOFF_TIMEOUT_S:
                self._repair_result(rp.finish(took_off=False))
        elif rp.phase == "move":
            rp.record(t, s)
            if t - rp.t0 >= repairmod.HOLD_S:
                self._repair_result(rp.finish(took_off=True))
        elif rp.phase == "landing" and s.on_ground and self.pilot.mode == "idle":
            rp.phase = "idle"

    def _repair_result(self, r: dict) -> None:
        if self.pilot.mode in ("takeoff", "hover"):
            self.pilot.land(self.sim.estimate)
        elif self.pilot.mode != "land":
            self.pilot = self._new_pilot()  # it never got up: motors off
        msg = ("✅ Fixed! " if r["passed"] else "❌ ") + r["headline"]
        if r["passed"] and r["stars"]:
            msg += " " + "⭐" * r["stars"]
        self.notices.append(msg)
        self.pilot.message = msg
        if r["passed"]:
            self._emit("best", self.state.pos_m)
