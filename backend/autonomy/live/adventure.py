"""🗺 The Adventure trail: chapters, their set-ups, checkpoints and respawns.

Part of MissionSim (live/core.py): these methods use its state (self.sim, self.pilot, ...).
"""

from __future__ import annotations

from backend.games import trail as trailmod
from backend.sim.physics import State
from backend.vision import conditions as weathermod


class AdventureMixin:
    """🗺 The Adventure trail: chapters, their set-ups, checkpoints and respawns."""

    # ---- 🗺 the adventure trail (games/trail.py) ----

    def trail_command(self, action: str, chapter=None) -> str:
        """start [chapter] | go | next | chapter n | retry | help | quit."""
        if action == "start":
            self.load_openworld(True)  # also ends any delivery, race, course or old trail
            self.trail = trailmod.Trail()
            idx = int(chapter) - 1 if chapter else self.trail.progress["unlocked"] - 1  # the next one to do
            return self._trail_begin(idx, from_start=True)
        tr = self.trail
        if tr is None:
            raise ValueError("Start the 🗺 Adventure trail first.")
        if action == "go":
            tr.go()
            return ""
        if action == "chapter":
            try:
                idx = int(chapter) - 1
            except (TypeError, ValueError):
                raise ValueError("Which chapter? A number.") from None
            return self._trail_begin(idx, from_start=True)
        if action == "retry":
            return self._trail_begin(tr.chapter_i, from_start=True)
        if action == "next":
            if tr.phase != "debrief":
                raise ValueError("Finish this chapter first." if tr.phase != "done" else "That was the last chapter!")
            flying = self.pilot.sp.armed and not self.state.on_ground
            ground = trailmod.CHAPTERS[tr.chapter_i + 1].needs_ground_start()
            return self._trail_begin(tr.chapter_i + 1, from_start=ground or not flying)  # flying: carry on from here
        if action == "help":
            x, y, label = tr.use_help()
            if self.state.on_ground and not self.pilot.sp.armed and self.gps_settle_left_s() > 0:
                return "Wait for the GPS to settle first."
            return "🆘 " + self.start_travel(x, y, label, trail_help=True).replace("🚁 ", "", 1)
        if action == "quit":
            self._end_trail()
            return "🗺 Trail closed. Your stars are saved: pick 🗺 Adventure trail to carry on."
        raise ValueError("Trail: start, go, next, chapter, retry, help or quit.")

    def _trail_begin(self, index: int, from_start: bool) -> str:
        msg = self.trail.begin(index, from_start)  # raises for a locked chapter, before anything moves
        self.travel = None
        wind = self.trail.chapter.wind
        if wind is not None:
            speed, from_deg, gust = wind
            toward = (from_deg + 180.0) % 360.0
            self.set_wind(speed, trailmod.compass_to_enu_deg(toward), gust)
            self._trail_wind = True
            msg += f" 🌬 Wind {speed:g} m/s from the {trailmod.compass_word(from_deg)}, gusting {gust:g} m/s more."
        elif self._trail_wind:
            self.set_wind(0.0, 0.0, 0.0)
            self._trail_wind = False
        extra = self._trail_setup(self.trail.chapter)
        if from_start:
            self.reset()  # on the ground at the chapter's start (with the camera on, it knows where it is there)
        return f"{msg} {extra}".strip()

    def _trail_setup(self, ch) -> str:
        """Switch on what this chapter needs (a battery; no GPS + the camera + fog; night), after switching off what
        the last chapter switched on."""
        self._trail_undo()
        su = dict(ch.setup)
        said = []
        if "battery" in su:
            cells, mah = su["battery"]
            self.set_battery(True, cells, mah)
            self._trail_changed.add("battery")
            said.append(f"🔋 Battery on: {cells}S {mah:.0f} mAh, full.")
        if "sensors" in su:
            self.set_sensors(True, 1.0, True, str(su["sensors"]))
            self.set_flow(str(su.get("flow", "off")))
            self.set_gps(not su.get("gps", True))
            self._trail_changed.add("nav")
            said.append("📵 No GPS: the down-camera navigates.")
        if "weather" in su:
            self.set_weather(**{**weathermod.CLEAR.to_dict(), **su["weather"]})
            self._trail_changed.add("weather")
        return " ".join(said)

    def _trail_undo(self) -> None:
        done = self._trail_changed
        if "battery" in done:
            self.set_battery(False)
        if "nav" in done:
            self.set_gps(False)
            self.set_flow("off")
            self.set_sensors(False)
        if "weather" in done:
            self.set_weather()
        self._trail_changed = set()

    def _end_trail(self) -> None:
        if getattr(self, "trail", None) is None:
            return
        self.trail = None
        if self._trail_wind:
            self.set_wind(0.0, 0.0, 0.0)
            self._trail_wind = False
        self._trail_undo()

    def trail_locks_autopilot(self) -> bool:
        """While a chapter is being flown, the kid flies: no "fly me there" or click-to-go (🆘 Help is the way out)."""
        return self.trail is not None and self.trail.phase in ("intro", "flying", "crashed")

    def trail_info(self) -> dict | None:
        return self.trail.info() if self.trail is not None else None

    def _update_trail(self, s: State, dt_s: float) -> None:
        armed = self.pilot.sp.armed or self.travel is not None or self.prec_lander is not None
        est = self.sim.estimate.pos_m if self.sim.estimator is not None else None
        b = self.sim.battery
        tr = self.trail
        before, phase = tr.step_i, tr.phase
        for msg in tr.update(s, dt_s, armed, est, b.soc if b is not None else None, self.conditions.led):
            self.notices.append(msg)
            self.pilot.message = msg
        if tr.step_i > before and before < len(tr.chapter.steps):  # ✨ quiet: the trail plays its own sounds
            done = tr.chapter.steps[before]
            if done.kind in ("gate", "balloon") and done.x_m is not None:
                self._emit("ring", done.xyz, quiet=True)
        if tr.phase in ("debrief", "done") and phase not in ("debrief", "done"):
            self._emit("finish", s.pos_m, quiet=True)
