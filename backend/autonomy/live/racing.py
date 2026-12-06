"""🏁 Ring races (+ ✈ the agile autopilot) and 🎯 chase a moving target.

Part of MissionSim (live/core.py): these methods use its state (self.sim, self.pilot, ...).
"""

from __future__ import annotations

import math
import time

import numpy as np

from backend.games import chase as chasemod
from backend.games import why as whymod
from backend.games.race import TRACKS, Race
from backend.sim import terrain
from backend.sim.control import Setpoint
from backend.sim.physics import State

from ..agile import METHOD_NAMES as AGILE_NAMES
from ..agile import METHODS as AGILE_METHODS
from ..agile import TrackFollower, plan_track


class RacingMixin:
    """🏁 Ring races (+ ✈ the agile autopilot) and 🎯 chase a moving target."""

    def load_race(self, track_id: str | None) -> str:
        """Load a rings-race track (or None to stop racing) and put the drone on its start pad."""
        if track_id is not None and track_id not in TRACKS:
            raise ValueError(f"Unknown track '{track_id}'. Choose one of: {', '.join(TRACKS)}.")
        self.race = Race(track_id) if track_id else None
        self.agile_plan = None
        if track_id:
            self.course_id, self.mission = None, None  # a race replaces a course
            self.terrain = None
            self.openworld = False
            self._end_delivery()
            self._end_trail()
            self._end_chase()
            self.explore_args = None
        self.reset()
        if not track_id:
            return "Race off."
        best = f" Best time so far: {self.race.best_s:.1f} s." if self.race.best_s is not None else ""
        return f"Race: {self.race.track['title']}. {self.race.track['tip']} The clock starts at take-off.{best}"

    def race_info(self) -> dict | None:
        if not self.race:
            return None
        info = self.race.info()
        if self.agile_plan is not None:
            info["autopilot"] = {"method": self.agile_method, "path": self.agile_plan.to_dict()["path"]}
        return info

    # ---- ✈ race autopilot: a minimum-snap trajectory through the rings (autonomy/agile.py) ----

    def start_agile(self, method: str, tilt_deg: float) -> str:
        if not self.race:
            raise ValueError("Load a race track first: the autopilot plans a trajectory through its rings.")
        if method not in AGILE_METHODS:
            raise ValueError(f"Unknown method '{method}'. Choose one of: {', '.join(AGILE_METHODS)}.")
        tilt = float(min(45.0, max(10.0, tilt_deg)))
        if self.gps_settle_left_s() > 0:
            raise ValueError("Wait for the GPS to settle first.")
        self.agile_plan = plan_track(self.race.track_id, method, 12.0, tilt_deg=tilt)
        self.agile_method, self.agile_phase, self.agile = method, "climb", None
        self.prec_lander = None
        if self.pilot.mode == "idle":  # take off with the pilot's own take-off, then the autopilot climbs to the start
            self.pilot.takeoff(self.state, float(self.agile_plan.points[0][2]))
        plan = self.agile_plan
        n = len(plan.rings)
        if plan.trajectory is None:
            what = f"straight lines through the {n} ring centres, chased by a carrot at up to 3 m/s"
        else:
            pk = plan.trajectory.peaks()
            what = (f"a smooth {plan.trajectory.duration_s:.1f} s trajectory through the {n} rings (top speed "
                    f"{pk['speed_m_s']:.1f} m/s, leaning up to {pk['tilt_deg']:.0f}°)")
        return (f"✈ Autopilot ({AGILE_NAMES[method]}): {what}. Going to the start point; the clock starts with the "
                "lap. Any flying button takes over.")

    def _agile_setpoint(self, s: State) -> Setpoint:
        plan = self.agile_plan
        x0, y0, z0 = (float(v) for v in plan.points[0])
        est = self.sim.estimate
        if self.agile_phase == "climb":
            sp = Setpoint(armed=True, alt_m=z0, position_control=True, x_m=x0, y_m=y0)
            near = math.dist(est.pos_m, (x0, y0, z0)) < 0.3 and float(abs(est.vel_m_s).max()) < 0.3
            if near and not s.on_ground:
                self.race.restart()
                self._race_prev_pos = None
                self.agile = TrackFollower(plan, self.agile_method, t_start_s=s.time_s)
                self.agile_phase = "fly"
            return sp
        sp = self.agile.setpoint_for(est, s.time_s, s)
        if self.agile.done:
            self._end_agile(sp, finished=True)
        return sp

    def _end_agile(self, sp: Setpoint, finished: bool) -> None:
        f = self.agile
        self.agile, self.agile_phase = None, None
        self.pilot = self._new_pilot()
        self.pilot.sp = Setpoint(armed=True, alt_m=sp.alt_m, position_control=True, x_m=sp.x_m, y_m=sp.y_m)
        self.pilot.mode = "hover"
        if not finished or f is None:
            msg = "✈ Autopilot off: you have the controls."
        elif f.lap_s is not None:
            msg = (f"✈ Autopilot lap: all {len(f.plan.rings)} rings in {f.lap_s:.1f} s "
                   f"({AGILE_NAMES[self.agile_method]}). Hovering: you have the controls.")
        else:
            msg = (f"✈ Autopilot: flew through {f.next_ring} of {len(f.plan.rings)} rings. Hovering: you have the "
                   "controls.")
        self.notices.append(msg)
        self.pilot.message = msg

    def _update_race(self, s: State) -> None:
        """Check the rings once per physics step, on the TRUE position (passing a ring is a physical fact)."""
        pos = s.pos_m.copy()
        if self._race_prev_pos is not None:
            coded = self.code is not None and self.code.run is not None and self.code.run.status == "running"
            auto = self.agile_phase == "fly" or coded  # 🧩 a program's lap is an autopilot lap (never a best time)
            armed = auto or (self.pilot.sp.armed and self.agile_phase is None)  # the clock waits while it climbs to the start
            before = self.race.next_ring
            for msg in self.race.update(self._race_prev_pos, pos, s.time_s, armed, autopilot=auto):
                self.notices.append(msg)
                self.pilot.message = msg
            if self.race.start_t_s is not None and self.race.finish_s is None:  # 💡 this attempt, for its card
                lap = self._lap
                lap["vmax"] = max(lap["vmax"], float(math.hypot(s.vel_m_s[0], s.vel_m_s[1])))
                roll, pitch, _ = s.euler_rad()
                lap["tilt"] = max(lap["tilt"], math.degrees(max(abs(roll), abs(pitch))))
            if self.race.next_ring > before:  # ✨ a burst in the ring it just went through
                ring = self.race.rings[before]
                self._emit("ring", ring.centre)
                self._lap["offsets"].append(float(np.linalg.norm(pos - ring.centre)))
            if self.race.finish_s is not None and not self._race_done_fx:
                self._race_done_fx = True
                self._emit("best" if self.race.new_best else "finish", pos)
                if not auto:
                    r = self.race
                    self._set_why(whymod.race_card(self._why_n, self._lap["vmax"], self._lap["tilt"], self._lap["offsets"],
                                                   r.splits_s, r.rings[0].radius_m if r.rings else 0.9))
        self._race_prev_pos = pos

    # ---- 🎯 chase: follow a moving target (games/chase.py, autonomy/tracking.py) ----

    def chase_command(self, action: str, kind=None, method=None, on=None) -> str:
        """start {kind} | retry | follow | you | spotlight {on} | method {method} | stop."""
        if action in ("start", "retry"):
            kind = str(kind or (self.chase.kind.id if self.chase else "car"))
            if kind not in chasemod.T.KINDS:
                raise ValueError(f"Chase: walker, bike or car, not '{kind}'.")
            method = str(method or (self.chase.method if self.chase else "ff"))
            if method not in chasemod.T.METHODS:
                raise ValueError(f"Follow method is one of {', '.join(chasemod.T.METHODS)}.")
            self.load_openworld(True)  # also ends a trail, a delivery or an old chase
            self.reset()  # on the ground at home; the target waits for you to take off
            self._chase_runs = getattr(self, "_chase_runs", 0) + 1  # each round a different way round the roads
            self.chase = chasemod.Chase(kind, seed=self.seed + 7 * self._chase_runs, method=method)
            self._chase_f, self._chase_img_sent = None, (-1, -1.0)
            k = self.chase.kind
            return (f"🎯 Chase {k.name}! {k.icon} It sets off along the road east of home when you take off. Keep it in "
                    f"the camera picture for {chasemod.ROUND_S / 60:.0f} minutes. 🔦 Spotlight keeps the nose on it while "
                    "you fly; 🤖 Follow lets the autopilot do it (no stars).")
        ch = self.chase
        if ch is None:
            raise ValueError("Start a 🎯 chase first.")
        if action == "follow":
            if ch.phase != "on":
                return "Take off first: the target starts moving when you're in the air."
            ch.set_mode("follow")
            self.travel = None
            return f"🤖 Following {ch.kind.name} ({ch.method}). Any flying button gives you the controls back."
        if action == "you":
            self._chase_take_over()
            return "🕹 You have the controls."
        if action == "spotlight":
            ch.spotlight = bool(on) if on is not None else not ch.spotlight
            return "🔦 Spotlight on: the nose follows the target." if ch.spotlight else "🔦 Spotlight off: Q/E turn the nose."
        if action == "method":
            if method not in chasemod.T.METHODS:
                raise ValueError(f"Follow method is one of {', '.join(chasemod.T.METHODS)}.")
            ch.method = str(method)
            return f"🤖 Follow method: {method}."
        if action in ("stop", "quit"):
            self._end_chase()
            return "🎯 Chase over."
        raise ValueError("Chase: start, retry, follow, you, spotlight, method or stop.")

    def _end_chase(self) -> None:
        """Every scene change comes through here (course, race, terrain, open world, deliveries, explore, chase), so it
        also ends a 🧩 code or 🔧 fix-it level (those start their own scene afterwards)."""
        if getattr(self, "chase", None) is not None:
            self.chase = None
        self.code = None
        rp = getattr(self, "repair", None)
        if rp is not None:
            self.repair = None
            if rp.level.wind_m_s:
                self.set_wind(0.0, 0.0, 0.0)  # the level's wind goes with it

    def _chase_crash(self) -> None:
        if getattr(self, "chase", None) is not None:
            if self.chase.mode == "follow":
                self.chase.mode = "you"
            msg = self.chase.on_crash()
            if msg:
                self.notices.append(msg)

    def _chase_take_over(self) -> None:
        ch = self.chase
        if ch is not None and ch.mode == "follow":
            ch.mode = "you"
            self.pilot.hover(self.sim.estimate)
            self.notices.append("🕹 You have the controls.")

    def _update_chase(self, s: State, dt_s: float) -> None:
        est = self.sim.estimate
        armed = self.pilot.sp.armed
        for msg in self.chase.step(s, est.pos_m, float(est.euler_rad()[2]), armed, dt_s, s.time_s, self.conditions):
            self.notices.append(msg)
            self.pilot.message = msg

    def _chase_setpoint(self, s: State, dt_s: float) -> Setpoint:
        """🤖 Follow: stand off behind the target, nose and camera on it; lost = hold here, a little higher, and look."""
        ch = self.chase
        if self.failsafe_active():
            ch.mode = "you"
            self.notices.append("🤖 Follow stopped: no position (GPS lost).")
            return self.apply_failsafe(self.pilot.update(self.sim.estimate, dt_s, s))
        est = self.sim.estimate
        if self._chase_f is None or s.time_s - self._chase_f[0] >= 0.02:  # the follow point: 50 times a second
            self._chase_f = (s.time_s, ch.follow(s.time_s, est.pos_m))
        f = self._chase_f[1]
        p = self.pilot.sp
        if f is None:  # lost: hold position, climb a little to see further
            sp = Setpoint(armed=True, alt_m=min(p.alt_m + 2.0 * dt_s, ch.kind.follow_alt_m + 6.0), yaw_rad=p.yaw_rad,
                          position_control=True, x_m=p.x_m, y_m=p.y_m)
        else:
            vff = None if f["vel_ff"] is None else (f["vel_ff"][0], f["vel_ff"][1], 0.0)
            yaw = p.yaw_rad if f["yaw"] is None else p.yaw_rad + (((f["yaw"] - p.yaw_rad) + math.pi) % (2 * math.pi) - math.pi)
            alt = p.alt_m + float(np.clip(f["alt"] - p.alt_m, -1.0 * dt_s, 1.5 * dt_s))  # change height gently
            sp = Setpoint(armed=True, alt_m=alt, yaw_rad=yaw, position_control=True, x_m=f["x"], y_m=f["y"],
                          vel_ff_m_s=vff)
        self.pilot.sp = Setpoint(armed=True, alt_m=sp.alt_m, yaw_rad=sp.yaw_rad, position_control=True,
                                 x_m=sp.x_m, y_m=sp.y_m)  # so taking over carries on from here
        self.pilot.mode = "hover"
        if self._check_openworld(s):
            ch.mode = "you"
            self.pilot.mode = "idle"
            self.pilot.sp.armed = False
            sp.armed = False
        return sp

    def _chase_snapshot(self) -> dict | None:
        ch = self.chase
        if ch is None:
            return None
        out = ch.snapshot(self.state.time_s, self.state.pos_m[:2])
        seq, t_sent = self._chase_img_sent
        if ch.img_seq != seq and self.state.time_s - t_sent >= chasemod.IMAGE_EVERY_S:
            out["image"] = ch.image_b64()
            self._chase_img_sent = (ch.img_seq, self.state.time_s)
        else:
            out["image"] = None
        return out

    def _agile_snapshot(self) -> dict | None:
        if self.agile_phase is None:
            return None
        f = self.agile
        out = {"method": self.agile_method, "phase": self.agile_phase, "t_s": None, "duration_s": None, "error_m": None,
               "rings_passed": f.next_ring if f else 0}
        tr = self.agile_plan.trajectory
        if tr is not None:
            out["duration_s"] = round(tr.duration_s, 2)
        if f is not None and f.t0 is not None:
            out["t_s"] = round(self.state.time_s - f.t0, 2)
            ref = f.reference(self.state.time_s) if tr is not None else (f.ref_log[-1][1:] if f.ref_log else None)
            if ref is not None:
                out["error_m"] = round(math.dist(self.state.pos_m, ref), 3)
        return out
