"""Courses, missions, the 🌾 farm plans, 🎯 precision landing, 🗺 exploration + click-to-go, lidar, friends (formation), 🏔 terrain and the 🛠 builder's designs.

Part of MissionSim (live/core.py): these methods use its state (self.sim, self.pilot, ...).
"""

from __future__ import annotations

import base64
import math
import time
from types import SimpleNamespace

import numpy as np

from backend.sim import terrain
from backend.sim.config import DroneConfig
from backend.sim.control import Setpoint
from backend.sim.physics import State
from backend.sim.pilot import Pilot

from ..explore import FLY_ALT_M as EXPLORE_ALT_M
from ..explore import WORLDS as EXPLORE_WORLDS
from ..explore import LOCAL_PLANNERS, LOCALISATION, Explorer, World
from ..follower import Mission, MissionFollower
from ..formation import SHAPE_NAMES, Formation, LeaderInfo
from ..lidar import Perception, SenseFollower
from ..mission import PLANNERS, SCENARIOS, MissionError, scenario_mission
from ..plan import CompiledPlan, PlanError, PlanFollower, compile_plan, make_lander
from ..planner import PlanningError, plan_route
from ..precland import PrecisionLander
from ..site import FARM
from ..survey import CAMERA
from ..world import DRONE_RADIUS_M, SAFETY_MARGIN_M

from .consts import MIN_SPEED_M_S, MAX_SPEED_M_S, FARM_ID, GOTO_MAX_M, EXPLORE_MAP_EVERY_S, TERRAIN_CRASH_M_S, PRECLAND_MAX_DIST_M


class CoursesMixin:
    """Courses, missions, the 🌾 farm plans, 🎯 precision landing, 🗺 exploration + click-to-go, lidar, friends (formation), 🏔 terrain and the 🛠 builder's designs."""

    def _spawn_formation(self, keep_existing: bool = False) -> None:
        """Wingmen start on the ground at their slots around your drone."""
        s = self.sim.estimate
        self.formation.spawn(self.config, self.seed, s.pos_m[:2], s.euler_rad()[2], self.env, keep_existing)

    def set_formation(self, count, shape="v", spacing_m=1.5, avoid=True) -> str:
        try:
            count, spacing_m = int(count), float(spacing_m)
        except (TypeError, ValueError):
            raise ValueError("Formation needs numbers: count, spacing_m.") from None
        old = self.formation.count
        self.formation.configure(count, str(shape), spacing_m, bool(avoid))
        if count != old:
            self._spawn_formation(keep_existing=True)  # new wingmen appear on the ground below their slots
        if count == 0:
            return "Formation off: you fly alone."
        avoid_txt = "they avoid crashing into each other and into obstacles" if avoid else "NO collision avoidance: watch out"
        return (f"Formation: {count} wingm{'a' if count == 1 else 'e'}n in a {SHAPE_NAMES[shape]}, {spacing_m:.1f} m apart; "
                f"{avoid_txt}. They take off, fly and land with you.")

    def load_design(self, parts: dict, drain_speedup: float = 1.0) -> tuple[DroneConfig, str]:
        """Fly a Drone Builder design: its config, on its own battery. Returns (config, message)."""
        from dataclasses import replace

        from backend.sim.builder import DesignError, design

        try:
            d = design(parts)
        except DesignError as exc:
            raise ValueError(str(exc)) from None
        bat = replace(d["battery"], drain_speedup=float(drain_speedup))
        self.reset(d["config"])
        self.set_battery(True, cfg=bat)
        r = d["report"]
        if r["verdict"] == "won't fly":
            msg = f"{d['config'].name}: T/W {r['thrust_to_weight']:.2f}. Try Take off: it can't lift itself."
        else:
            msg = (f"{d['config'].name}: {r['mass_g']} g, T/W {r['thrust_to_weight']:.1f}, about "
                   f"{r['flight_time_min']:.0f} min of hover. Battery full: take off!")
        return d["config"], msg

    def load_course(self, scenario_id: str | None) -> str:
        """Load a built-in course (or None for an empty world) and put the drone on its start point."""
        if scenario_id is not None and scenario_id not in SCENARIOS and scenario_id != FARM_ID:
            raise ValueError(f"Unknown course '{scenario_id}'. Choose one of: {', '.join([*SCENARIOS, FARM_ID])}.")
        self.course_id = scenario_id
        self.terrain = None  # courses are built on flat ground
        self.openworld = False
        self._end_delivery()
        self._end_trail()
        self._end_chase()
        self.plan = None
        self.explore_args = None
        if scenario_id == FARM_ID:
            self.mission = Mission([(0.0, 0.0)], [b.box for b in FARM.buildings], 20.0, 3.0)
        else:
            self.mission = scenario_mission(scenario_id) if scenario_id else None
        self.race = None  # a course replaces a race
        self.reset()
        if not scenario_id:
            return "Free flight: no obstacles."
        if scenario_id == FARM_ID:
            return (f"🌾 {FARM.title}: 3 fields, buildings, 2 no-fly zones (red) and 2 landing pads. Plan a flight in the "
                    "🧭 Mission planner, or fly it yourself.")
        return f"Loaded '{SCENARIOS[scenario_id]['title']}'. Fly it yourself, or press Fly mission."

    # ---- 🏔 terrain (sim/terrain.py) ----

    def load_terrain(self, terrain_id: str | None) -> str:
        """Fly over hills or a real downloaded place (None = back to flat ground). Replaces any course or race."""
        new = terrain.load(terrain_id) if terrain_id else None  # raises ValueError for an unknown name
        if self.race:
            self.race = None
            self.agile_plan = None
        self.course_id, self.mission, self.plan, self.explore_args = None, None, None, None
        self.terrain = new
        self.openworld = False
        self._end_delivery()
        self._end_trail()
        self._end_chase()
        self._terrain_version += 1
        self.reset()
        if not new:
            return "Flat ground again."
        lo, hi = float(new.heights_m.min()), float(new.heights_m.max())
        return (f"🏔 {new.title}: the ground goes from {lo:+.0f} m to {hi:+.0f} m compared with home. Altitude is "
                "measured from home (like a real barometer), so watch out for the hills!")

    def terrain_info(self) -> dict | None:
        return self.terrain.to_dict() if self.terrain else None

    def _check_terrain_impact(self, s: State) -> bool:
        """A hard touch-down away from home on a hill = a crash into the hillside: motors off."""
        ph = self.sim.physics
        speed = ph.last_impact_m_s
        if not self.terrain or speed <= 0.0:
            return False
        ph.last_impact_m_s = 0.0
        if speed > TERRAIN_CRASH_M_S and self.pilot.sp.armed:
            ground = self.terrain.height(float(s.pos_m[0]), float(s.pos_m[1]))
            msg = (f"💥 Hit the ground at {speed:.1f} m/s, on ground {ground:+.1f} m above home. Altitude is measured "
                   "from home, not from the ground below: climb before flying toward a hill.")
            self.notices.append(msg)
            self.pilot.message = msg
            self._crashed(s, "crash")
            return True
        return False

    def course_info(self) -> dict | None:
        """Everything the 3D view needs to draw the course (sent once per change, not every frame)."""
        if not self.mission:
            return None
        m = self.mission
        if self.course_id == FARM_ID:
            p = self.plan
            return {
                "id": FARM_ID, "title": FARM.title,
                "waypoints": [list(w) for w in (p.waypoints if p else m.waypoints)],
                "obstacles": [b.to_dict() for b in m.obstacles],
                "cruise_alt_m": p.spec["altitude_m"] if p else m.cruise_alt_m,
                "safety_zone_m": DRONE_RADIUS_M + SAFETY_MARGIN_M,
                "route": [[round(a, 3), round(b, 3)] for a, b in p.route] if p else None,
                "planner": "plan" if p else None,
                "site": FARM.to_dict(),
                "plan": p.to_dict() if p else None,
                "footprint_per_m": [CAMERA.footprint_m(1.0)[0], CAMERA.footprint_m(1.0)[1]],
            }
        if self.course_id and self.course_id.startswith("explore_") and self.explore_args is not None:
            w = EXPLORE_WORLDS[self.explore_args["world"]]
            return {"id": self.course_id, "title": w.title, "waypoints": [list(w.start)],
                    "obstacles": [b.to_dict() for b in w.walls], "cruise_alt_m": EXPLORE_ALT_M, "safety_zone_m": 0.0,
                    "route": None, "planner": None, "explore": True}
        return {
            "id": self.course_id,
            "title": SCENARIOS[self.course_id]["title"],
            "waypoints": [list(p) for p in m.waypoints],
            "obstacles": [b.to_dict() for b in m.obstacles],
            "cruise_alt_m": m.cruise_alt_m,
            "safety_zone_m": DRONE_RADIUS_M + SAFETY_MARGIN_M,
            "route": [[round(a, 3), round(b, 3)] for a, b in self.route] if self.route else None,
            "planner": self.planner,
        }

    # ---- 🗺 autonomous exploration (autonomy/explore.py) ----

    def start_explore(self, world: str, local: str = "dwa", localisation: str = "gps", movers: bool = False) -> str:
        """Load an exploration world, switch on the noisy sensors + EKF, take off and let the explorer fly."""
        if world not in EXPLORE_WORLDS:
            raise ValueError(f"Unknown world '{world}'. Choose one of: {', '.join(EXPLORE_WORLDS)}.")
        if local not in LOCAL_PLANNERS:
            raise ValueError(f"Unknown local planner '{local}'. Choose one of: {', '.join(LOCAL_PLANNERS)}.")
        if localisation not in LOCALISATION:
            raise ValueError(f"Unknown localisation '{localisation}'. Choose one of: {', '.join(LOCALISATION)}.")
        w = EXPLORE_WORLDS[world]
        self.race = None
        self.openworld = False
        self._end_delivery()
        self._end_chase()
        self.plan = None
        self.course_id = f"explore_{world}"
        self.mission = Mission([w.start], list(w.walls), EXPLORE_ALT_M, 1.5)
        self.explore_args = {"world": world, "local": local, "localisation": localisation, "movers": bool(movers)}
        self.gps_outage = False
        self.set_sensors(True, 1.0, True, "ekf")  # the explorer needs the EKF (scan matching feeds it)
        self.reset()  # on the ground at the start
        self.sim.estimator.settled = True  # it starts knowing where it is (as if calibrated), like the Lab
        self.explorer = Explorer(w, local, localisation, bool(movers), self.seed)
        self.explore_phase = "takeoff"
        self._explore_map_sent_s, self._explore_events_seen = -1.0, 0
        self.pilot.takeoff(self.state, EXPLORE_ALT_M)
        who = " Someone is walking around in there." if movers else ""
        how = {"gps": "GPS + EKF", "dead_reckoning": "no GPS: motion sensors only (watch it drift)",
               "slam": "no GPS: lidar scan matching (SLAM)"}[localisation]
        return (f"🗺 Exploring {w.title} with only its lidar. Local planner: {LOCAL_PLANNERS[local]}; position: {how}."
                f"{who} Grey floor = unknown, light = seen free, red = walls it has mapped. Any flying button takes over.")

    def start_goto(self, x_m: float, y_m: float, mode: str = "3d", safe_alt_m: float | None = None) -> str:
        """📍 Fly to a clicked spot, finding the way with the lidar (in any scene). In an exploration world it keeps
        the map it has already built; elsewhere it starts a fresh map (it doesn't get the obstacle list)."""
        x, y = float(x_m), float(y_m)
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError("Click on the ground to pick a spot.")
        if self.follower is not None:
            self._take_over()
        if self.agile_phase is not None:
            st = self.state
            self._end_agile(Setpoint(armed=True, alt_m=float(st.pos_m[2]), position_control=True,
                                     x_m=float(st.pos_m[0]), y_m=float(st.pos_m[1])), finished=False)
        self.prec_lander = None
        s = self.state
        ex = self.explorer
        reuse = ex is not None and self.course_id and self.course_id.startswith("explore_")
        sx, sy = float(s.pos_m[0]), float(s.pos_m[1])
        if reuse:
            x0, x1, y0, y1 = ex.w.bounds
            outside = not (x0 <= x <= x1 and y0 <= y <= y1)
            if outside and mode == "flat":
                raise ValueError("That's outside the walls, and 'around only' can't climb: pick 'over' or '3D lidar'.")
            if outside and math.hypot(x - sx, y - sy) > GOTO_MAX_M:
                raise ValueError(f"That's {math.hypot(x - sx, y - sy):.0f} m away: click within {GOTO_MAX_M:.0f} m of the drone.")
        else:
            if math.hypot(x - sx, y - sy) > GOTO_MAX_M:
                raise ValueError(f"That's {math.hypot(x - sx, y - sy):.0f} m away: click within {GOTO_MAX_M:.0f} m of the drone.")
            pad = 8.0
            bounds = (min(sx, x) - pad, max(sx, x) + pad, min(sy, y) - pad, max(sy, y) + pad)
            boxes = list(self.mission.obstacles) if self.mission else []
            if self.openworld:
                boxes = self._openworld_boxes((sx + x) / 2, (sy + y) / 2, math.hypot(x - sx, y - sy) / 2 + 2 * pad)
            ex = Explorer(World("here", boxes, (sx, sy), bounds), "dwa", "gps", False, self.seed)
            self.explorer = ex
            self.explore_args = {"world": "here", "local": "dwa", "localisation": "gps", "movers": False}
        ex.set_target(x, y, mode=mode, safe_alt_m=safe_alt_m)
        ex.energy = self._energy_model()
        self._explore_events_seen = len(ex.events)
        self._explore_map_sent_s = -1.0
        flying = self.pilot.sp.armed and not s.on_ground
        self.explore_phase = "explore" if flying else "takeoff"
        if not flying:
            self.pilot.takeoff(s, max(EXPLORE_ALT_M, float(self.pilot.sp.alt_m) if self.pilot.sp.armed else EXPLORE_ALT_M))
        how = "with what its lidar has mapped so far" if reuse else "with only its lidar: it doesn't know where the obstacles are"
        way = {"flat": "around things, at flying height",
               "over": f"OVER everything: up to the safe height {ex.safe_alt_m:g} m, straight across",
               "3d": "with a 3D lidar: around or over, whichever costs less energy"}[mode]
        return f"📍 Going to ({x:.1f}, {y:.1f}) {how}, {way}. It replans when it sees something in the way."

    def _energy_model(self):
        """🧗 Energy per metre for this drone: its mass, and its hover power (measured now if hovering)."""
        from ..flyover import Energy

        m = float(self.config.mass_kg)
        p = float(self.sim.physics.last_rotor_power_w)
        if not (self.pilot.sp.armed and not self.state.on_ground and p > 1.0):
            p = 120.0 * m ** 1.5  # a typical drone, until it's been seen hovering
        return Energy(mass_kg=m, hover_w=p)

    def _explore_setpoint(self, s: State, dt_s: float) -> Setpoint:
        ex = self.explorer
        ex.before_step(self.sim)  # lidar, scan matching, map; crash check on the TRUE position (walls + people)
        if self.explore_phase == "takeoff":
            sp = self.pilot.update(self.sim.estimate, dt_s, s)
            if not s.on_ground and s.pos_m[2] > 0.8 * EXPLORE_ALT_M:
                self.explore_phase = "explore"
                self.pilot.mode = "hover"
            if ex.phase != "crashed":
                return sp
        sp = ex.setpoint_for(self.sim.estimate, s.time_s, s)
        for ev in ex.events[self._explore_events_seen:]:
            msg = ev["message"] if ev["message"].startswith("📍") else f"🗺 {ev['message']}"
            self.notices.append(msg)
            self.pilot.message = msg
        self._explore_events_seen = len(ex.events)
        if ex.phase == "crashed":
            self.explore_phase = "crashed"
            self._hit_wall(s)
            self.pilot = self._new_pilot()  # motors off: idle until Reset
            self.pilot.message = self.notices[-1] if self.notices else "Crashed."
            return Setpoint(armed=False)
        if ex.phase in ("done", "arrived", "unreachable"):
            self._end_explore(sp, ex.phase)
        return sp

    def _end_explore(self, sp: Setpoint, why: str) -> None:
        """Stop exploring (finished, or you took over); keep the explorer so its map stays on screen."""
        self.explore_phase = why
        self.pilot = self._new_pilot()
        self.pilot.sp = Setpoint(armed=True, alt_m=sp.alt_m, position_control=True, x_m=sp.x_m, y_m=sp.y_m)
        self.pilot.mode = "hover"
        if why == "stopped":
            msg = "🗺 Exploration stopped: you have the controls."
            self.notices.append(msg)
            self.pilot.message = msg

    def _explore_snapshot(self) -> dict | None:
        ex = self.explorer
        if ex is None:
            return None
        t = self.state.time_s
        movers = [[*(round(v, 2) for v in m.where(t)), m.size_m] for m in ex.w.movers] if ex.movers_on else []
        out = {**self.explore_args, "phase": self.explore_phase, "coverage": round(ex.coverage(), 3),
               "est_err_m": round(float(math.dist(self.sim.estimate.pos_m[:2], self.state.pos_m[:2])), 3),
               "scan_matches": ex.matches, "brakes": ex.brakes, "goals": len(ex.goals),
               "path": [[round(x, 2), round(y, 2)] for x, y in ex.path],
               "goal": [round(v, 2) for v in ex.grid.center(*ex.goal)] if ex.goal is not None else None,
               "target": [round(v, 2) for v in ex.target] if ex.target is not None else None,
               "path_alt": [round(a, 2) for a in ex.path_alt] if ex.target is not None and ex.goto_mode != "flat" else None,
               "goto_mode": ex.goto_mode if ex.target is not None else None, "alt_cmd": round(ex.alt_cmd, 2),
               "route": ex.route_info,
               "cloud": (np.round(ex.hmap.hits[:: max(1, len(ex.hmap.hits) // 300)], 2).tolist()
                         if ex.hmap is not None and ex.target is not None and len(ex.hmap.hits) else None),
               "people": movers,
               "tracked": [[round(float(m["c"][0]), 2), round(float(m["c"][1]), 2), round(float(m["v"][0]), 2),
                            round(float(m["v"][1]), 2)] for m in ex.movers_seen]}
        if t - self._explore_map_sent_s >= EXPLORE_MAP_EVERY_S or self._explore_map_sent_s < 0:
            self._explore_map_sent_s = t
            g = ex.grid
            cells = np.zeros((g.nx, g.ny), np.uint8)
            cells[g.free()] = 1
            cells[g.occupied()] = 2
            out["map"] = {"x0": g.x0, "y0": g.y0, "res": g.res, "nx": g.nx, "ny": g.ny,
                          "cells": base64.b64encode(cells.T.tobytes()).decode()}  # row-major in y: row j = y index
        return out

    # ---- 🌾 farm: flight plans, precision landing, down camera ----

    def start_plan(self, spec: dict) -> str:
        """Fly a task plan on the farm (from the 🧭 Mission planner). Re-checked here: a plan with a FAIL is refused."""
        if self.course_id != FARM_ID:
            self.load_course(FARM_ID)
        try:
            plan = compile_plan(spec, FARM, self.config, self.battery_cfg)
        except PlanError as exc:
            raise ValueError(str(exc)) from None
        fails = [f"{c['label']}: {c['detail']}" for c in plan.checks if c["status"] == "fail"]
        if fails:
            raise ValueError("Not flying this plan. " + " ".join(fails))
        self.reset()
        self.plan = plan
        self.mission = Mission(list(plan.waypoints), list(plan.buildings), plan.spec["altitude_m"], plan.spec["speed_m_s"])
        self.route, self.planner = list(plan.route), "plan"
        self.follower = PlanFollower(plan, make_lander(plan, FARM, self.seed))
        self._events_seen = 0
        self.pilot.mode = "mission"
        est = plan.estimate
        self.pilot.message = f"Flying the plan: {len(plan.waypoints) - 1} waypoints, about {est['time_s'] / 60:.1f} min."
        return (f"Plan started: {est['distance_m']:.0f} m, about {est['time_s'] / 60:.1f} min, ~{est['battery_used_pct']:.0f} % "
                f"of the battery" + (f", {est['photos']} photos" if est["photos"] else "") + "."
                + (" Try ⏩ to speed up time." if self.time_scale == 1 else ""))

    def _make_cropmaps(self, plan: CompiledPlan, photos: list[dict]) -> None:
        """Stitch each surveyed field's photos into a crop-health map, in a background thread (takes ~0.1-1 s),
        so the live simulation never stutters."""
        import threading

        from ..cropmap import build_map, remember

        self.cropmap_busy = True
        self.notices.append("🌱 Stitching the survey photos into a crop-health map...")

        def work() -> None:
            maps = []
            try:
                for sv in plan.surveys:
                    shots = [p for p in photos if p["line"] is not None and plan.labels[p["line"]].startswith(sv["field"] + " ")]
                    if shots:
                        m = build_map(sv["field"], sv["polygon"], shots, seed=self.seed)
                        m["id"] = remember(m)
                        maps.append(m)
                found = sum(len(m["findings"]) for m in maps)
                self.notices.append(f"🌱 Crop-health map ready: {found} problem patch(es) found. Open 🗺 Field map.")
            except Exception as exc:  # noqa: BLE001  (report, don't kill the sim)
                self.notices.append(f"Couldn't make the crop-health map: {exc}")
            self.cropmaps = maps
            self._cropmaps_version += 1
            self.cropmap_busy = False

        threading.Thread(target=work, name="cropmap", daemon=True).start()

    def _pads(self) -> list[tuple[float, float, float]]:
        if self.trail is not None and dict(self.trail.chapter.setup).get("precland"):
            return [(s.x_m, s.y_m, 1.0) for s in self.trail.chapter.steps if s.kind == "land"]  # 🗺 a marked pad
        return [(p.x_m, p.y_m, p.size_m) for p in FARM.pads] if self.course_id == FARM_ID else []

    def start_precland(self, mode: str = "vision") -> str:
        """🎯 Land on the nearest pad (farm only), with the camera or by GPS."""
        if mode not in ("vision", "gps"):
            raise ValueError("Precision landing mode is 'vision' or 'gps'.")
        trail_pads = self._pads() if self.trail is not None else []
        if self.course_id != FARM_ID and not trail_pads:
            raise ValueError("Load the 🌾 farm first: it has landing pads with markers.")
        s, est = self.state, self.sim.estimate
        if s.on_ground or not self.pilot.sp.armed:
            raise ValueError("Take off first.")
        self._take_over()
        pads = [SimpleNamespace(name="the island pad", x_m=x, y_m=y, size_m=m) for x, y, m in trail_pads] or FARM.pads
        pad = min(pads, key=lambda p: math.hypot(p.x_m - est.pos_m[0], p.y_m - est.pos_m[1]))
        d = math.hypot(pad.x_m - est.pos_m[0], pad.y_m - est.pos_m[1])
        if d > PRECLAND_MAX_DIST_M:
            raise ValueError(f"The nearest pad ({pad.name}) is {d:.0f} m away: fly within {PRECLAND_MAX_DIST_M:.0f} m of it first.")
        self.travel = None
        self.prec_lander = PrecisionLander((pad.x_m, pad.y_m, pad.size_m), mode, self.seed, self._pads())
        self.prec_lander.conditions = self.conditions
        if self.trail is not None:
            self.trail.note_precland()
        self.pilot.mode = "precland"
        how = "looking for its marker with the down camera" if mode == "vision" else "on its GPS position only"
        self.pilot.message = f"🎯 Landing on {pad.name}, {how}."
        return self.pilot.message

    def set_camera(self, enabled: bool) -> str:
        self.camera_on = bool(enabled)
        self._camera_img = None
        return ("📷 Down camera on: what a camera under the drone sees (128 × 96 pixels)." if enabled else "Down camera off.")

    def _no_fly_check(self, s: State) -> None:
        if self.course_id != FARM_ID:
            return
        x, y = float(s.pos_m[0]), float(s.pos_m[1])
        inside = next((z.name for z in FARM.no_fly if z.box.distance_2d(x, y) == 0.0 and not s.on_ground), None)
        if inside != self._in_no_fly:
            if inside:
                msg = f"⚠ You flew into the no-fly zone '{inside}'. Get out!"
                self.notices.append(msg)
                self.pilot.message = msg
            self._in_no_fly = inside

    def _precland_setpoint(self, s: State) -> Setpoint:
        lander = self.prec_lander
        n = len(lander.events)
        x, y, alt = lander.update(s.time_s, self.sim.estimate, s)
        for _, _, msg in lander.events[n:]:
            self.notices.append(msg)
            self.pilot.message = msg
        sp = Setpoint(armed=True, alt_m=alt, yaw_rad=self.pilot.sp.yaw_rad, position_control=True, x_m=x, y_m=y)
        if s.on_ground and alt < 0.2:
            err = math.hypot(s.pos_m[0] - lander.pad[0], s.pos_m[1] - lander.pad[1])
            msg = f"🎯 Landed {err:.2f} m from the pad centre ({'camera' if lander.mode == 'vision' else 'GPS only'})."
            self.notices.append(msg)
            self.pilot = self._new_pilot()
            self.pilot.message = msg
            self.prec_lander = None
            sp.armed = False
        return sp

    # ---- mission autopilot ----

    def start_mission(self, planner: str, cruise_speed_m_s: float | None = None) -> str:
        if not self.mission:
            raise ValueError("Load a course first.")
        if self.course_id == FARM_ID:
            raise ValueError("On the farm, plan the flight in the 🧭 Mission planner.")
        if planner not in PLANNERS:
            raise ValueError(f"Planner must be one of: {', '.join(PLANNERS)}.")
        speed = self.mission.cruise_speed_m_s if cruise_speed_m_s is None else float(cruise_speed_m_s)
        if not MIN_SPEED_M_S <= speed <= MAX_SPEED_M_S:
            raise ValueError(f"Cruise speed must be between {MIN_SPEED_M_S} and {MAX_SPEED_M_S} m/s.")
        self.mission.cruise_speed_m_s = speed
        try:
            route, _ = plan_route(self.mission.waypoints, self.mission.obstacles,
                                  "straight" if planner == "lidar" else planner, self.mission.cruise_alt_m)
        except (PlanningError, MissionError) as exc:
            raise ValueError(str(exc)) from None
        self.reset()  # back to the start point, clock at 0 (the follower times its phases from t = 0)
        self.route, self.planner = route, planner
        self.follower = SenseFollower(self.mission, self.seed) if planner == "lidar" else MissionFollower(self.mission, route, planner)
        self._events_seen = 0
        self.pilot.mode = "mission"
        wait = self.gps_settle_left_s()
        self.pilot.message = f"Mission ({planner}): " + (f"waiting {wait:.0f} s for GPS to settle." if wait > 0 else "taking off.")
        gps = f" Waiting {wait:.0f} s for GPS to settle first." if wait > 0 else ""
        return f"Mission started with the {planner} planner at {speed:.1f} m/s.{gps}"

    def _end_mission(self, state: State) -> None:
        """The autopilot is finished: give the controls back."""
        phase = self.follower.phase
        self.follower_done = self.follower
        self.follower = None
        self.pilot = self._new_pilot()
        if phase == "stuck":
            self.pilot.mode = "hover"  # Pilot.hover() needs a flying mode to start from
            self.pilot.hover(self.sim.estimate)
            self.pilot.message = "Stuck: the potential field can't find a way. You have the controls."
        elif phase == "crashed":
            self.pilot.message = "Crashed into an obstacle. Press Reset or Fly mission to try again."
        elif isinstance(self.follower_done, PlanFollower) and self.follower_done.plan.land:
            land = self.follower_done.plan.land
            err = math.hypot(state.pos_m[0] - land["x_m"], state.pos_m[1] - land["y_m"])
            cam = self.follower_done.camera
            photos = f" {len(cam.photos)} photos taken." if cam else ""
            self.pilot.message = f"Plan complete. Landed on {land['place']}, {err:.2f} m from its centre.{photos}"
            self.notices.append(self.pilot.message)
            if cam and cam.photos and self.follower_done.plan.surveys:
                self._make_cropmaps(self.follower_done.plan, list(cam.photos))
        else:
            self.pilot.message = "Mission complete. Landed at the final waypoint."

    def _step_formation(self, sp: Setpoint, dt_s: float) -> None:
        """Tell the wingmen what the leader is doing, step them, and check drone-to-drone collisions."""
        s = self.state
        landing = self.pilot.mode == "land" or (self.follower is not None and self.follower.phase == "land")
        phase = "off" if not sp.armed else "landing" if landing else "flying"
        est = self.sim.estimate
        leader = LeaderInfo(est.pos_m.copy(), est.vel_m_s.copy(), sp.yaw_rad, sp.alt_m, phase,
                            self.follower is not None, s.pos_m, s.on_ground)
        obstacles = self.mission.obstacles if self.mission else []
        self.notices += self.formation.step(leader, obstacles, dt_s)
        said, leader_hit = self.formation.check_collisions(s.pos_m, sp.armed and not s.on_ground)
        self.notices += said
        if said:
            self.pilot.message = said[-1]
        if leader_hit:
            self.follower = None
            self.pilot = self._new_pilot()  # motors off: you're idle until Reset
            self.pilot.message = said[-1]
            sp.armed = False

    def set_lidar(self, enabled: bool) -> str:
        self.lidar_on = bool(enabled)
        self.lidar_view = Perception(self.seed) if self.lidar_on else None
        if not enabled:
            return "Lidar off."
        return ("📡 Lidar on: 72 laser beams sweep a full circle at the drone's height, 10 times a second (8 m range). "
                "Red dots = its map of what it has hit. Load a course to see it map the obstacles.")

    def perception(self) -> Perception | None:
        if isinstance(self.follower, SenseFollower):
            return self.follower.perception
        return self.lidar_view
