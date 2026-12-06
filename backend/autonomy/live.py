"""Missions in the live Fly view: a course (obstacles + waypoints) in the 3D world, and a mission autopilot.

With a course loaded:
  - you can fly it yourself (keyboard / buttons). Touching an obstacle stops the motors, like in the Lab.
  - "Fly mission" puts the drone on the start point, plans a route with the chosen planner, and lets the
    same MissionFollower as the Lab fly it, in real time. It navigates on the estimate (so with sensor
    noise on it can be fooled, like a real autopilot); crashes and ground contact use the truth. When it lands, crashes or gets stuck, the
    controls come back to you (stuck = it hovers where it is).
  - Hover / Land / Fly-to during a mission take over from the autopilot.
"""

from __future__ import annotations

import base64
import math
import time
from collections import deque
from types import SimpleNamespace

import numpy as np

from backend.sim.config import DroneConfig
from backend.sim.control import Setpoint
from backend.sim.physics import State
from backend.sim.pilot import Pilot
from backend.sim import terrain
from backend.sim.runner import RealtimeSim
from backend.sim.terrain import Terrain

from backend.games.delivery import BATTERY as DELIVERY_BATTERY
from backend.games.delivery import Delivery
from backend.games.race import TRACKS, Race
from backend.autonomy import avoid as avoidmod
from backend.games import chase as chasemod
from backend.games import trail as trailmod
from backend.games import coding as codingmod
from backend.games import repair as repairmod
from backend.games import wallet as walletmod
from backend.games import why as whymod
from backend.sim.control import CascadedController
from backend.games import worlds as worldsmod

from .agile import METHOD_NAMES as AGILE_NAMES
from .agile import METHODS as AGILE_METHODS
from .agile import TrackFollower, TrackPlan, plan_track
from .follower import Mission, MissionFollower
from .lidar import Perception, SenseFollower
from .plan import CompiledPlan, PlanError, PlanFollower, compile_plan, make_lander
from .precland import PrecisionLander, image_b64, render
from .site import FARM
from .survey import CAMERA
from .explore import FLY_ALT_M as EXPLORE_ALT_M
from .explore import LOCAL_PLANNERS, LOCALISATION, WORLDS as EXPLORE_WORLDS
from .explore import Explorer, World
from backend.swarm import show as lightshow
from backend.vision import conditions as weathermod
from backend.vision import flow as flowcam
from backend.vision import places as placemem

from . import openworld
from . import travel as travelmod
from .formation import SHAPE_NAMES, Formation, LeaderInfo
from .mission import PLANNERS, SCENARIOS, MissionError, scenario_mission
from .planner import PlanningError, plan_route
from .world import DRONE_RADIUS_M, SAFETY_MARGIN_M, clearance_m

MIN_SPEED_M_S, MAX_SPEED_M_S = 0.3, 3.0
FARM_ID = "farm"  # the 🌾 farm: fields, buildings, no-fly zones, landing pads (site.py)
GOTO_MAX_M = 40.0  # 📍 click-to-go outside an exploration world: the lidar map is built around the drone and the spot
EXPLORE_MAP_EVERY_S = 0.5  # 🗺 the explorer's map goes to the UI twice a second (sim time)
CAMERA_SEND_EVERY_S = 0.2  # down-camera pictures go to the UI 5 times a second (sim time)
FLOW_BLIND_BELOW_M = 1.0  # 👁 below this the flow camera can't track yet: no GPS-loss failsafe while taking off with it on
TERRAIN_CRASH_M_S = 2.5  # 🏔 touching the ground faster than this away from home = a crash (a landing is ~0.5)
RETRY_AFTER_S = 2.0  # 🎮 Play: after a crash, back on the ground at a safe spot this soon (sim time)
SAFE_SPOT_EVERY_S = 0.5  # where it has flown safely, remembered this often (the last 20 s)
FX_KEEP = 24  # ✨ effect events kept for the UI (it draws each new one once, by its number)
STARS_CHECK_S = 2.0  # 🗺 how often (wall clock) to look for new ⭐ on the world map
PRECLAND_MAX_DIST_M = 12.0  # 🎯 precision landing needs a pad within this distance
TRAIL_LOCKED = ("🗺 On the trail you fly it yourself: that's how you learn! Stuck? Press 🆘 Help (it costs this "
                "chapter's third star).")


class MissionSim(RealtimeSim):
    """The live simulator plus an optional course and mission autopilot."""

    def __init__(self, config: DroneConfig, seed: int = 0):
        self.course_id: str | None = None
        self.mission: Mission | None = None
        self.route: list[tuple[float, float]] | None = None
        self.planner: str | None = None
        self.follower: MissionFollower | None = None
        self.race: Race | None = None  # rings race (a game); never loaded together with a course
        self._race_prev_pos = None
        self.follower_done: MissionFollower | None = None
        self.formation = Formation()  # wingmen that follow your drone (0 = off); kept across resets
        self.lidar_on = False  # 📡 show the lidar + its map while you fly (a lidar mission always has one)
        self.lidar_view: Perception | None = None
        self._lidar_sent: tuple[int, int] | None = None  # (which map, version) the UI already has
        self.plan: CompiledPlan | None = None  # 🌾 the flight plan being flown / last flown on the farm
        self.prec_lander: PrecisionLander | None = None  # 🎯 precision landing started from the button
        self.camera_on = False  # 📷 show the down camera's picture
        self._camera_img = None
        self._camera_next_s = 0.0
        self._camera_sent_s = -1.0
        self._photos_sent = -1
        self._in_no_fly: str | None = None
        self.cropmaps: list[dict] = []  # 🌱 crop-health maps from the last survey (made in a background thread)
        self.cropmap_busy = False
        self._cropmaps_version = 0
        self._cropmaps_sent = 0
        self.agile_plan: TrackPlan | None = None  # ✈ race autopilot: the planned trajectory (kept to draw after the lap)
        self.agile: TrackFollower | None = None
        self.agile_method = "geometric"
        self.agile_phase: str | None = None  # "climb" (to the start point) | "fly" | None = off
        self.explorer: Explorer | None = None  # 🗺 autonomous exploration (kept after it ends, to show the map)
        self.explore_phase: str | None = None  # "takeoff" | "explore" | "done" | "crashed" | "stopped" | None
        self.explore_args: dict | None = None
        self._explore_map_sent_s = -1.0
        self._explore_events_seen = 0
        self.terrain: Terrain | None = None  # 🏔 real/hilly ground instead of the flat plane (None = flat)
        self._terrain_version = 0
        self.conditions = weathermod.CLEAR  # 🌦 night / fog / rain, for every sensor (vision/conditions.py); kept across resets
        self.flow_method = "off"  # 👁 camera navigation (vision/flow.py): off | flow | keyframe; kept across resets
        self.flow_nav: flowcam.FlowNav | None = None
        self.loop_on = True  # 🔁 recognise places (loop closure) while camera navigation is on; kept across resets
        self.loop_closer: placemem.LoopCloser | None = None
        self._loop_seen = 0
        self._loop_sent = -1
        self._flow_sent_s = -1.0
        self.travel: travelmod.Traveller | None = None  # 🚁 "fly me there" autopilot (travel.py)
        self.delivery: Delivery | None = None  # 📦 delivery missions (games/delivery.py), open world only
        self.chase: chasemod.Chase | None = None  # 🎯 follow a moving target (games/chase.py), open world only
        self.travel_mode = "map"  # 🚁 fly-me-there: 'map' (knows every tree) | 'sense' (eyes only: depth camera, no map)
        self._chase_img_sent = (-1, -1.0)
        self._chase_f = None
        self._rtl_travel = False
        self._dl_step = 0
        self.show: lightshow.Show | None = None  # ✨ a drone light show (swarm/show.py); runs beside your own drone
        self._show_step = 0
        self._show_paths_sent = -1
        self.auto_retry = False  # 🎮 Play turns this on: a crash puts you back at a safe spot after RETRY_AFTER_S
        self._retry_at_s: float | None = None
        self._retry_pose: tuple[float, float, float] | None = None  # x, y, yaw for start_state during a retry
        self._safe_spots: deque[tuple[float, float, float, float]] = deque(maxlen=40)  # (t, x, y, yaw) flown safely
        self._safe_next_s = 0.0
        self.fx: deque[list] = deque(maxlen=FX_KEEP)  # ✨ [number, kind, x, y, z, quiet] for sparkles / puffs
        self._fx_n = 0
        self.coins_got: set[str] = set()  # 🪙 collected in this open world (kept across resets, like a game)
        self._stars_seen: int | None = None  # ⭐ on the world map at the last check (None = not checked yet)
        self._stars_next_check = 0.0  # time.monotonic() of the next check
        self.purse = {"coins": 0, "stars": 0}  # 🪙 wallet + ⭐ map total, for the Play top bar
        self.code: codingmod.CodeGame | None = None  # 🧩 a code-the-drone level (its course is a race track)
        self.repair: repairmod.RepairGame | None = None  # 🔧 a fix-the-drone level (one controller setting is wrong)
        self.why: dict | None = None  # 💡 the latest "why did that happen?" card (games/why.py)
        self._why_n = 0
        self._lap = {"vmax": 0.0, "tilt": 0.0, "offsets": []}  # this race attempt, for its why card
        self._last_vel = np.zeros(3)  # the velocity one step before a crash (for the crash card)
        self.coin_score = 0
        self._coins_version = 0
        self._coins_sent = -1
        self.openworld = False  # 🌍 the endless countryside (openworld.py); off = the usual empty field
        self.trail: trailmod.Trail | None = None  # 🗺 the adventure trail (games/trail.py), open world only
        self._trail_wind = False  # the trail set the wind (so it calms it again when it ends)
        self._trail_changed: set[str] = set()  # what the trail switched on (battery, nav, weather): off again after
        self._ow_collider = openworld.Collider()
        self._ow_step = 0
        super().__init__(config, seed)

    # ---- course ----

    def start_state(self) -> State | None:
        if self.trail is not None:  # 🗺 on the ground at the last checkpoint, facing the next step
            x, y, yaw = self.trail.respawn_pose
            s = State.at(0.0, yaw_rad=yaw)
            s.pos_m[:2] = (x, y)
            return s
        if self._retry_pose is not None:  # 🎮 back at a safe spot after a crash
            x, y, yaw = self._retry_pose
            s = State.at(0.0, yaw_rad=yaw)
            s.pos_m[:2] = (x, y)
            if self.terrain:
                s.pos_m[2] = self.terrain.height(x, y)
            return s
        if self.race:
            s = State.at(0.0)
            s.pos_m[:2] = self.race.track["start"]
            return s
        if not self.mission:
            return None
        s = State.at(0.0)
        s.pos_m[:2] = self.mission.waypoints[0]
        return s

    def reset(self, config: DroneConfig | None = None, seed: int | None = None) -> None:
        self.follower = None
        self.route = None
        self.planner = None
        if self.race:
            self.race.restart()  # Reset = try the race again
        self._race_prev_pos = None
        self._race_done_fx = False
        self.prec_lander = None
        self.travel = None
        self.agile, self.agile_phase = None, None
        self.explorer, self.explore_phase = None, None
        self._camera_img, self._camera_next_s, self._camera_sent_s = None, 0.0, -1.0
        self._photos_sent = -1
        self._in_no_fly = None
        super().reset(config, seed)  # start_state() may use a pending retry's safe spot
        self._lap = {"vmax": 0.0, "tilt": 0.0, "offsets": []}
        if getattr(self, "repair", None) is not None:
            self._apply_repair()  # 🔧 the broken (or half-fixed) controller survives a reset
            if self.repair.phase in ("takeoff", "move"):
                self.repair.phase = "idle"  # a reset (or a crash) ends the test flight
        if getattr(self, "code", None) is not None and self.code.run is not None and self.code.run.status == "running":
            self.code.run.status, self.code.run.message = "stopped", "⏹ Stopped by the reset."
        self._retry_at_s, self._retry_pose = None, None
        self._safe_spots.clear()
        self._safe_next_s = 0.0
        self.lidar_view = Perception(self.seed) if self.lidar_on else None  # Reset = an empty map
        self.sim.physics.ground_height_fn = self.terrain.height if self.terrain else None
        self._rtl_travel = False
        if self.delivery is not None and self.delivery.phase == "to_dropoff":
            self.delivery.phase = "to_pickup"  # a reset drops the parcel: go and get it again
            self.notices.append("📦 The parcel fell off in the reset: pick it up again.")
        if self.openworld:
            self.pilot.max_range_m = openworld.RANGE_M  # the world has no edge (a fresh Pilot has the 200 m leash)
        self._make_flow_nav()
        self._ow_was_on_ground = True
        self._spawn_formation()
        if self.trail is not None:
            msg = self.trail.after_reset()
            if msg:
                self.notices.append(msg)
                self.pilot.message = msg

    def _new_pilot(self) -> Pilot:
        """A fresh pilot (an autopilot hands back the controls), keeping the open world's range and the speed mode."""
        p = Pilot()
        p.cruise_m_s = self.cruise_m_s
        if self.openworld:
            p.max_range_m = openworld.RANGE_M
        return p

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

    def set_wind(self, speed_m_s, direction_deg, gust_m_s) -> str:
        msg = super().set_wind(speed_m_s, direction_deg, gust_m_s)
        self.formation.set_env(self.env)  # the wind blows on everyone
        return msg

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

    # ---- 🌍 the open world (openworld.py) ----

    def load_openworld(self, on: bool) -> str:
        """The endless countryside (on), or back to the empty field (off). Replaces any course, race or terrain."""
        self._end_trail()  # the trail starts the world itself, then sets itself up again
        self._end_chase()  # so does the chase
        if on:
            self.race, self.agile_plan = None, None
            self.course_id, self.mission, self.plan, self.explore_args = None, None, None, None
            self.terrain = None
            self._terrain_version += 1
        self.openworld = bool(on)
        if not on:
            self._end_delivery()
        self._ow_collider = openworld.Collider()
        self.coins_got, self.coin_score = set(), 0
        self._coins_version += 1
        self.reset()
        if not on:
            return "Back to the empty field."
        names = ", ".join(f"{lm.icon} {lm.name.removeprefix('the ')}" for lm in openworld.LANDMARKS)
        return (f"🌍 Open world: roads, villages, forests, farms and lakes that never end. Landmarks to find: {names}. "
                "Trees and houses are solid, and water is wet. Pick 🐇 a faster speed to travel.")

    # ---- 👁 camera navigation (vision/flow.py) ----

    def set_flow(self, method: str) -> str:
        """Navigate by a downward camera + rangefinder (fused into the EKF), as well as or instead of GPS."""
        if method not in ("off", *flowcam.METHODS) or method == "none":
            raise ValueError("Camera navigation: choose off, flow or keyframe.")
        self.flow_method = method
        extra = ""
        if method != "off" and getattr(self.sim.estimator, "kind", None) != "ekf":
            self.set_sensors(True, self.sensor_cfg.noise_scale if self.sensor_cfg.enabled else 1.0, True, "ekf")
            extra = " Sensor noise switched on with the Kalman filter (the camera feeds the EKF)."
        if method != "off" and self.sim.estimator is not None and self.state.on_ground:
            self.sim.estimator.settled = True  # it starts on the pad, knowing where it is
        self._make_flow_nav()
        if method == "off":
            return "👁 Camera navigation off."
        how = ("optical flow: how fast the ground slides past = its speed" if method == "flow"
               else "keyframe VO: where it is compared with a remembered picture")
        return (f"👁 Camera navigation on ({how}). Try 📵 GPS outage now: it should keep its place. Over plain, shiny "
                f"or moving ground (roads from high up, water) it can't tell.{extra}")

    def _make_flow_nav(self) -> None:
        self.loop_closer, self._loop_seen, self._loop_sent = None, 0, -1
        if self.flow_method in ("off", "none"):
            self.flow_nav = None
            return
        if self.openworld:
            surface, boxes = "openworld", (lambda x, y, r: self._openworld_boxes(x, y, r))
        else:
            surface = "grass"
            boxes = (lambda x, y, r: [b for b in self.mission.obstacles if b.distance_2d(x, y) <= r]) if self.mission else None
        self.flow_nav = flowcam.FlowNav(self.flow_method, surface, seed=self.seed, boxes_fn=boxes)
        if self.loop_on:
            self.loop_closer = placemem.LoopCloser(surface, self.seed, boxes)
        if self.sim.estimator is not None and self.state.on_ground:
            self.sim.estimator.settled = True  # on the pad it knows where it is: the camera doesn't need a GPS fix

    def set_loop(self, on: bool) -> str:
        """🔁 Recognise places it has flown over before, and use them to undo the camera's drift (loop closure)."""
        self.loop_on = bool(on)
        if self.flow_nav is None:
            return "🔁 Saved. It works together with 👁 camera navigation: switch that on." if on else "🔁 Place recognition off."
        if on and self.loop_closer is None:
            boxes = self.flow_nav.boxes_fn
            self.loop_closer = placemem.LoopCloser(self.flow_nav.surface, self.seed, boxes)
            self._loop_seen, self._loop_sent = 0, -1
            return ("🔁 Remembering places from here on: every 1.5 m it keeps a little map tile. Fly a loop and come back: "
                    "when it recognises the ground, it corrects its drift.")
        if not on:
            self.loop_closer = None
            return "🔁 Place recognition off: the camera's small errors just add up now."
        return "🔁 Already remembering places."

    def _loop_notices(self) -> None:
        lc = self.loop_closer
        for c in lc.closures[self._loop_seen:]:
            if c.fix_m >= 0.25:
                self.notices.append(f"🔁 I know this place! I flew over it {c.ago_m:.0f} m ago. Moved my position "
                                    f"estimate by {c.fix_m:.2f} m.")
        self._loop_seen = len(lc.closures)

    def _loop_snapshot(self) -> dict | None:
        lc = self.loop_closer
        if lc is None:
            return None
        out = {**lc.stats(), "version": lc.version,
               "links": [[*c.at, *c.seen] for c in lc.closures[-12:]]}
        # the remembered path: only when it changed, at most twice a second
        if lc.version != self._loop_sent and self.state.time_s - getattr(self, "_loop_path_s", -1.0) >= 0.5:
            out["path"] = lc.path(every=2)
            self._loop_sent = lc.version
            self._loop_path_s = self.state.time_s
        return out

    def failsafe_active(self) -> bool:
        """The GPS-loss failsafe, unless the camera is giving the EKF good measurements (like ArduPilot switching its
        position source to optical flow)."""
        if self.flow_nav is not None and self.flow_nav.healthy(self.state.time_s):
            return False
        if self.flow_nav is not None and self.sim.estimate.pos_m[2] < FLOW_BLIND_BELOW_M:
            return False  # just taking off / landing: too close for the camera to track, and not going anywhere yet
        return super().failsafe_active()

    def _flow_snapshot(self) -> dict | None:
        f = self.flow_nav
        if f is None:
            return None
        out = {"method": self.flow_method, "ok": f.healthy(self.state.time_s, 0.5), "quality": round(f.quality, 1),
               "quality_min": flowcam.QUALITY_MIN, "range_m": None if f.range_m is None else round(f.range_m, 2),
               "height_source": f.height_source, "shift_px": [round(v, 2) for v in f.shift_px],
               "vel_m_s": [round(float(v), 2) for v in f.measured_vel], "used_pct": f.stats()["used_pct"], "image": None,
               "gain": round(f.gain, 1)}
        if f.last_img is not None and self.state.time_s - self._flow_sent_s >= CAMERA_SEND_EVERY_S:
            self._flow_sent_s = self.state.time_s
            out["image"] = base64.b64encode((np.clip(f.last_img, 0, 1) * 255).astype(np.uint8).tobytes()).decode("ascii")
            out["w"], out["h"] = flowcam.FLOW_CAMERA.width, flowcam.FLOW_CAMERA.height
        return out

    def openworld_info(self) -> dict | None:
        return openworld.info() if self.openworld else None

    def _ground_name(self) -> str | None:
        if not self.openworld:
            return None
        x, y = (float(v) for v in self.state.pos_m[:2])
        return openworld.SURFACE_NAMES[int(openworld.surface_at(np.array([x]), np.array([y]))[0])]

    def _check_openworld(self, s: State) -> bool:
        """Trees, houses and landmarks are solid; touching down on water is a splash. True = crashed (motors off).
        Checked at 50 Hz on the TRUE position, like every other collision."""
        self._ow_step += 1
        if not self.openworld or self._ow_step % 10 or not self.pilot.sp.armed:
            return False
        x, y, z = (float(v) for v in s.pos_m)
        what = self._ow_collider.hit(x, y, z)
        landed_now = s.on_ground and not self._ow_was_on_ground
        self._ow_was_on_ground = s.on_ground
        if what is None and landed_now:
            if openworld.surface_at(np.array([x]), np.array([y]))[0] == openworld.WATER:
                msg = "💦 Splash! It came down in the water. Motors off: drones and water don't mix."
                self.notices.append(msg)
                self.pilot.message = msg
                if self.trail is not None:
                    self.trail.on_crash("the water")
                self._chase_crash()
                self._crashed(s, "splash")
                return True
        if what is None:
            self._collect_coins(x, y, z)
            return False
        self._hit_wall(s)
        msg = f"💥 Hit {what} at {z:.1f} m up. Motors stopped. Climb higher, or go around."
        self.notices.append(msg)
        self.pilot.message = msg
        if self.trail is not None:
            self.trail.on_crash(what)
        self._chase_crash()
        self._crashed(s, "crash")
        return True

    def _collect_coins(self, x: float, y: float, z: float) -> None:
        """🪙 Fly through a coin (or a landmark's ⭐) to collect it. Judged on the TRUE position."""
        for cid, cx, cy, cz, value in self._ow_collider.coins_near(x, y):
            if cid not in self.coins_got and (cx - x) ** 2 + (cy - y) ** 2 + (cz - z) ** 2 < openworld.COIN_RADIUS_M**2:
                self.coins_got.add(cid)
                self.coin_score += value
                self._coins_version += 1
                self._emit("star" if value >= 10 else "coin", (cx, cy, cz), quiet=True)
                added = walletmod.collect(cid, value)  # 🪙 into the wallet (a landmark's ⭐ pays once, ever)
                self.purse["coins"] += added
                if value > 1:
                    self.notices.append(f"⭐ A star! +{value}. Score {self.coin_score}."
                                        + ("" if added else " (Its 🪙 were paid the first time you found it.)"))

    # ---- 🚁 travel: "fly me there" (travel.py) ----

    def set_travel_mode(self, mode: str) -> str:
        if mode not in ("map", "sense"):
            raise ValueError("Fly-me-there is 'map' (it knows the world) or 'sense' (eyes only).")
        self.travel_mode = mode
        return ("🗺 Fly-me-there uses the world's map: it knows every tree and tower before it sets off." if mode == "map" else
                "👁 Fly-me-there with eyes only: no map, a forward depth camera. It brakes for what it sees, climbs over "
                "wide things and goes round thin ones.")

    def start_travel(self, x_m, y_m, label: str | None = None, trail_help: bool = False, mode: str | None = None) -> str:
        """Fly to (x, y) by itself: safe height over everything on the way, straight there, down at the end.
        mode 'sense': no map, only a forward depth camera (autonomy/avoid.py)."""
        if self.trail_locks_autopilot() and not trail_help:
            raise ValueError(TRAIL_LOCKED)
        if not self.openworld:
            raise ValueError("Fly-me-there travel is for the 🌍 open world (it uses the world's map).")
        x, y = float(x_m), float(y_m)
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError("Pick a spot on the ground.")
        if self.gps_settle_left_s() > 0:
            return self.pilot._say("Wait for the GPS to settle first.")
        if self.follower is not None:
            self._take_over()
        self.prec_lander = None
        if self.agile_phase is not None:
            self.agile, self.agile_phase = None, None
        if self.explorer is not None and self.explore_phase in ("takeoff", "explore"):
            self.explore_phase = "stopped"
        est = self.sim.estimate
        sx, sy = float(est.pos_m[0]), float(est.pos_m[1])
        mode = "map" if (trail_help or self.delivery is not None) else str(mode or self.travel_mode)
        if mode not in ("map", "sense", "blind"):
            raise ValueError("Fly-me-there is 'map' or 'sense'.")
        if mode != "map":
            start_alt = float(est.pos_m[2]) if not self.state.on_ground else 0.0
            self.travel = avoidmod.SenseTraveller((sx, sy), (x, y), start_alt, self.cruise_m_s, label or f"({x:.0f}, {y:.0f})",
                                                  mode=mode, seed=self.seed)
            self.pilot.mode = "mission"
            r = avoidmod.sensor_range_m(self.conditions)
            see = (f"It can see {r:.0f} m ahead." if r >= avoidmod.RANGE_M else
                   f"⚠ It can only see {r:.0f} m in this weather, so it flies slowly." if r > 0 else
                   "⚠ It's too dark for the camera: switch the 💡 light on, or it won't move.")
            msg = (f"👁 Flying to {self.travel.label} with eyes only (no map): {math.hypot(x - sx, y - sy):.0f} m at "
                   f"{avoidmod.CRUISE_M:.0f} m up. {see} Any key or button takes over.") if mode == "sense" else (
                   f"🙈 Flying to {self.travel.label} blind: no map, no camera, {avoidmod.CRUISE_M:.0f} m up. Watch out!")
            self.pilot.message = msg
            return msg
        from backend.games.delivery import HOUSE_LOW_M
        d = self.delivery
        p = travelmod.plan((sx, sy), (x, y), openworld.boxes_near, d.zones if d else (),
                           house_clearance_m=HOUSE_LOW_M + 0.5 if d else None)
        start_alt = float(est.pos_m[2]) if not self.state.on_ground else 0.0
        self.travel = travelmod.Traveller(p, start_alt, self.cruise_m_s, label or f"({x:.0f}, {y:.0f})")
        self.pilot.mode = "mission"
        over = f", over {p.tallest} ({p.tallest_m:.0f} m)" if p.tallest else ""
        around = f" It goes round {', '.join(p.detours)}: too tall to fly over." if p.detours else ""
        if p.zone_detours:
            around += f" It goes round the centre of {', '.join(p.zone_detours)} (no-fly zone)."
        msg = (f"🚁 Flying to {self.travel.label}: {p.length_m:.0f} m at {p.cruise_alt_m:.0f} m up{over}, "
               f"{self.travel.speed:g} m/s.{around} Any key or button takes over.")
        self.pilot.message = msg
        return msg

    def _travel_setpoint(self, s: State, dt_s: float) -> Setpoint:
        tr = self.travel
        self.pilot.sp.armed = True  # flying (also when it took off by itself): crashes count, and taking over hovers
        if self.failsafe_active():
            self.travel = None
            self.notices.append("🚁 Travel stopped: no position (GPS lost).")
            return self.apply_failsafe(self.pilot.update(self.sim.estimate, dt_s, s))
        if isinstance(tr, avoidmod.SenseTraveller):
            tr.sense(s, self.sim.estimate, s.time_s, self.conditions)  # 👁 its own eyes, 10 times a second
            for msg in tr.events:
                self.notices.append(msg)
                self.pilot.message = msg
            tr.events.clear()
            if tr.state == "failed":
                self.travel = None
                self.pilot.hover(self.sim.estimate)
                return self.apply_failsafe(self.pilot.update(self.sim.estimate, dt_s, s))
        sp = tr.setpoint(self.sim.estimate, s.time_s, dt_s, float(self.pilot.sp.yaw_rad))
        if self._check_openworld(s):  # crashed into something (or a splash)
            self.travel = None
            self.pilot.mode = "idle"
            self.pilot.sp.armed = False
            sp.armed = False
            return sp
        self.pilot.sp.yaw_rad = sp.yaw_rad  # keep the nose where the route pointed it
        if tr.phase == "arrived":
            self.travel = None
            self.pilot.hover(self.sim.estimate)
            msg = f"📍 Arrived at {tr.label} in {tr.snapshot(0, 0, s.time_s)['seconds']:.0f} s."
            self.pilot.message = msg
            self.notices.append(msg)
        return sp

    # ---- 🌦 night, fog and rain (vision/conditions.py) ----

    def set_weather(self, light="day", fog_m=None, rain="none", led=False) -> str:
        try:
            c = weathermod.Conditions(str(light), None if fog_m in (None, "", 0) else float(fog_m), str(rain), bool(led))
        except (TypeError, ValueError) as exc:
            raise ValueError(str(exc)) from None
        self.conditions = c
        self._apply_conditions()
        if c.clear:
            return "☀️ A clear day: every sensor works as normal."
        bits = []
        if c.light != "day":
            bits.append(f"{'🌇 dusk' if c.light == 'dusk' else '🌙 night'}: cameras turn their gain up, and the noise with it"
                        + (" (the 💡 light helps, low down)" if c.led else ""))
        elif c.led:
            bits.append("💡 the downward light is on")
        if c.fog_m:
            bits.append(f"🌫 fog, {c.fog_m:g} m visibility: texture washes out with height, the lidar reaches only "
                        f"{weathermod.lidar_reach_m(8.0, c):.0f} m")
        if c.rain != "none":
            bits.append(f"🌧 {c.rain} rain: streaks in the camera, lidar beams lost or hitting drops")
        return "🌦 " + "; ".join(bits) + "."

    def _apply_conditions(self) -> None:
        """Every sensor that's running gets the conditions (cheap: called a few times a second)."""
        for obj in (self.flow_nav, self.loop_closer, self.lidar_view, self.explorer, self.prec_lander,
                    getattr(self.follower, "lander", None)):
            if obj is not None:
                obj.conditions = self.conditions

    # ---- ✨ light show (swarm/show.py) ----

    def start_show(self, action: str, n=20, method: str = "hungarian", program=None) -> str:
        if action == "stop":
            self.show = None
            return "✨ Show stopped."
        if action != "start":
            raise ValueError("Light show: start or stop.")
        try:
            n = int(n)
        except (TypeError, ValueError):
            raise ValueError("The number of drones must be a whole number.") from None
        if not 2 <= n <= lightshow.MAX_DRONES:
            raise ValueError(f"Between 2 and {lightshow.MAX_DRONES} drones.")
        if method not in lightshow.METHODS:
            raise ValueError(f"Unknown method '{method}'.")
        pics = lightshow.build_program(list(program or [{"kind": "heart"}]), n)
        self.show = lightshow.Show(n, pics, method, seed=self.seed)
        self._show_step, self._show_paths_sent = 0, -1
        worst = min(m.closest_planned_m for m in self.show.moves[1:-1]) if len(self.show.moves) > 2 else None
        warn = ""
        if worst is not None and worst < 2 * lightshow.COLLIDE_M:
            warn = (f" ⚠ The plan already brings two drones {worst:.2f} m apart (their propellers touch at "
                    f"{lightshow.COLLIDE_M:g} m): watch for collisions!")
        return (f"✨ Light show: {n} drones, {len(pics)} picture{'s' if len(pics) > 1 else ''} "
                f"({', '.join(p.name for p in pics)}), {lightshow.METHODS[method].split(':')[0].lower()} assignment, "
                f"{self.show.total_s:.0f} s.{warn} Look east!")

    def _show_snapshot(self) -> dict | None:
        sh = self.show
        if sh is None:
            return None
        out = sh.snapshot()
        if out["scene_index"] == self._show_paths_sent:
            out["paths"] = None  # the plan lines only when the picture changes
        else:
            self._show_paths_sent = out["scene_index"]
        return out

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

    def advance(self, wall_dt_s: float) -> int:
        n = super().advance(wall_dt_s)
        if self.trail is not None and self.trail.respawn_due():
            keep = list(self.notices)  # a reset clears the message list: keep the crash message
            self.travel = None
            self.reset()  # back on the ground at the last checkpoint (start_state)
            self.notices = keep + self.notices
        elif self._retry_at_s is not None and self.state.time_s >= self._retry_at_s:
            self._retry_now()
        if time.monotonic() >= self._stars_next_check:
            self._check_stars()
        return n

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

    # ---- 📦 deliveries (games/delivery.py) ----

    def start_delivery(self, action: str) -> str:
        """start | accept | decline | quit. Starting turns on the open world and a small battery."""
        if action == "start":
            if not self.openworld:
                self.load_openworld(True)
            self._end_trail()
            self._end_chase()
            self.set_battery(True, DELIVERY_BATTERY["cells"], DELIVERY_BATTERY["capacity_mah"])
            cfg = self.config
            wh = DELIVERY_BATTERY["cells"] * 3.7 * DELIVERY_BATTERY["capacity_mah"] / 1000.0
            self.delivery = Delivery(seed=self.seed, base_mass_kg=cfg.mass_kg, base_hover_w=152.0 * cfg.mass_kg ** 1.5,
                                     battery_wh=wh, payload_limit_kg=round(0.35 * cfg.mass_kg, 2),
                                     speed_m_s=max(self.cruise_m_s, travelmod.MIN_TRAVEL_SPEED_M_S))
            return ("📦 Deliveries! Read the job and the pre-flight check, then Accept or Decline. Pads glow on the map; "
                    "red circles are village centres (no-fly). Come down over a pad (under 2 m) and hold still for 2 s "
                    "to pick up or drop off. Land on the depot pad for a fresh battery.")
        d = self.delivery
        if d is None:
            raise ValueError("Start deliveries first.")
        if action == "accept":
            if d.offer is None:
                return "Finish this delivery first."
            j = d.accept()
            toward = (j.wind_from_deg + 180.0) % 360.0  # compass: where it blows TO
            self.set_wind(j.wind_m_s, (90.0 - toward) % 360.0, round(0.2 * j.wind_m_s, 2))
            first = "the parcel is here at the depot: hover low over the pad" if j.pickup.id == "depot" else f"fly to {j.pickup.name}"
            return (f"📦 Job {j.number} accepted: {j.weight_kg:.2f} kg to {j.dropoff.name}. Wind {j.wind_m_s:g} m/s. First, {first}.")
        if action == "decline":
            d.speed_m_s = max(self.cruise_m_s, travelmod.MIN_TRAVEL_SPEED_M_S)
            return "📦 " + d.decline()
        if action == "quit":
            self._end_delivery()
            return "📦 Deliveries over."
        raise ValueError("Delivery: start, accept, decline or quit.")

    def _end_delivery(self) -> None:
        if getattr(self, "delivery", None) is not None:
            self.delivery = None
            self.sim.physics.set_payload(0.0)

    def delivery_info(self) -> dict | None:
        return self.delivery.static_info() if self.delivery else None

    def _update_delivery(self, s: State, dt_s: float) -> None:
        d = self.delivery
        d.speed_m_s = max(self.cruise_m_s, travelmod.MIN_TRAVEL_SPEED_M_S)  # the energy estimate follows your speed
        for msg in d.update(s, dt_s):
            self.notices.append(msg)
            self.pilot.message = msg
        kg = d.carrying()
        if abs(kg - self.sim.physics.payload_kg) > 1e-9:
            self.sim.physics.set_payload(kg)
        b = self.sim.battery
        if (b is not None and s.on_ground and not self.pilot.sp.armed and b.soc < 0.98
                and math.hypot(s.pos_m[0], s.pos_m[1]) < 3.0):
            self.set_battery(True, DELIVERY_BATTERY["cells"], DELIVERY_BATTERY["capacity_mah"])
            self.notices.append("🔋 Fresh battery from the depot.")

    def check_battery(self) -> None:
        """The battery failsafe; in the open world its 'fly home' is a safe travel (over the trees, round zones)."""
        super().check_battery()
        if self.openworld and self._batt_fs == "rtl" and not self._rtl_travel:
            self._rtl_travel = True
            try:
                self.start_travel(self.home_xy[0], self.home_xy[1], "home (battery low)")
            except ValueError:
                pass
        if self._batt_fs == "rtl" and self.travel is None and self._rtl_travel and self.pilot.mode == "hover":
            est = self.sim.estimate
            if math.hypot(est.pos_m[0] - self.home_xy[0], est.pos_m[1] - self.home_xy[1]) < 1.0:
                self._batt_fs = "land"
                self.pilot.land(est)

    def _openworld_boxes(self, x: float, y: float, r_m: float) -> list:
        return [b for b, _ in openworld.boxes_near(x, y, r_m)] if self.openworld else []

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
        from .flyover import Energy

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

        from .cropmap import build_map, remember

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

    def _take_over(self) -> None:
        """Hover / Land / Fly-to during a mission: stop the autopilot, keep its current target."""
        if not self.follower:
            return
        sp = self.follower._sp
        self.follower = None
        self.pilot = self._new_pilot()
        self.pilot.sp = Setpoint(armed=True, alt_m=sp.alt_m, position_control=True, x_m=sp.x_m, y_m=sp.y_m)
        self.pilot.mode = "hover"
        self.notices.append("Autopilot off: you have the controls.")

    # ---- every physics step ----

    def next_setpoint(self, dt_s: float) -> Setpoint:
        if self.show is not None:
            self._show_step += 1
            if self._show_step % 10 == 0:  # the show drones fly at 50 Hz
                for msg in self.show.step(dt_s * 10):
                    self.notices.append(msg)
        if self.flow_nav is not None:
            self.flow_nav.before_step(self.sim)  # 👁 20 times a second: a picture, a match, an EKF update
            if self.loop_closer is not None and self.sim.step_count % 25 == 0:
                self.loop_closer.step(self.sim)  # 🔁 remember places, recognise old ones
                if len(self.loop_closer.closures) != self._loop_seen:
                    self._loop_notices()
        sp = self._leader_setpoint(dt_s)
        if self.formation.count:
            self._step_formation(sp, dt_s)
        return sp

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

    def abort_autopilot(self) -> None:
        if self.travel is not None:
            self.travel = None
            self.notices.append("🚁 Travel stopped by the battery failsafe.")
        if self.prec_lander is not None:
            self.prec_lander = None
            self.pilot.mode = "hover"
            self.notices.append("🎯 Precision landing aborted by the battery failsafe.")
        if self.follower:
            self._take_over()
            self.notices.append("Mission aborted by the battery failsafe.")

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

    def _leader_setpoint(self, dt_s: float) -> Setpoint:
        s = self.state
        self.check_battery()
        if self._dl_step % 50 == 0 and not self.conditions.clear:
            self._apply_conditions()
        self._dl_step += 1
        if self.delivery is not None:
            if self._dl_step % 10 == 0:  # 50 Hz
                self._update_delivery(s, dt_s * 10)
        if self.lidar_view is not None and not isinstance(self.follower, SenseFollower):
            if self.openworld and self._ow_step % 250 == 0:  # the lidar's obstacle list follows the drone (every 0.5 s)
                self._ow_lidar_boxes = self._openworld_boxes(float(s.pos_m[0]), float(s.pos_m[1]), 30.0)
            obstacles = getattr(self, "_ow_lidar_boxes", []) if self.openworld else (self.mission.obstacles if self.mission else [])
            self.lidar_view.update(s.time_s, s, self.sim.estimate, obstacles)
        if self.race:
            self._update_race(s)
        if self.trail is not None:
            self._update_trail(s, dt_s)
        if self.chase is not None and self._dl_step % 10 == 0:  # 50 Hz
            self._update_chase(s, dt_s * 10)
        if (self.code is not None or self.repair is not None) and self._dl_step % 10 == 0:  # 50 Hz
            self._update_lessons(s)
        self._no_fly_check(s)
        if self.camera_on and s.time_s >= self._camera_next_s:
            self._camera_next_s = s.time_s + CAMERA_SEND_EVERY_S
            self._camera_img = render(s, self._pads(), None)
        if self.prec_lander is not None:
            return self._precland_setpoint(s)
        if self.explorer is not None and self.explore_phase in ("takeoff", "explore"):
            return self._explore_setpoint(s, dt_s)
        if self.agile_phase == "climb" and self.pilot.mode in ("takeoff", "idle"):
            sp = self.apply_failsafe(self.pilot.update(self.sim.estimate, dt_s, s))  # let the pilot take off first
            if not s.on_ground and s.pos_m[2] > 0.5 * float(self.agile_plan.points[0][2]):
                self.pilot.mode = "hover"
            return sp
        if self.chase is not None and self.chase.phase == "on":
            if self.chase.mode == "follow":
                return self._chase_setpoint(s, dt_s)
            yaw = self.chase.spotlight_yaw(s.time_s, self.sim.estimate.pos_m)
            if yaw is not None and self.pilot.sp.armed and self.pilot.mode == "hover":  # 🔦 nose on the target
                self.pilot.sp.yaw_rad += ((yaw - self.pilot.sp.yaw_rad) + math.pi) % (2 * math.pi) - math.pi
        if self.travel is not None:
            return self._travel_setpoint(s, dt_s)
        if self.agile_phase is not None:
            if self.failsafe_active():
                self._end_agile(self.pilot.sp, finished=False)
                self.notices.append("✈ Autopilot stopped: GPS lost.")
            else:
                return self._agile_setpoint(s)
        if self.follower and self.gps_settle_left_s() > 0:
            self.follower._t_last = s.time_s  # the autopilot's clock starts once it may take off
            return Setpoint(armed=False, position_control=True, x_m=float(s.pos_m[0]), y_m=float(s.pos_m[1]))
        if self.follower and self.failsafe_active():
            self._take_over()  # a mission can't navigate without GPS: abort, the failsafe holds the drone
            self.notices.append("Mission aborted: GPS lost.")
        if self.follower:
            sp = self.follower.setpoint_for(self.sim.estimate, s.time_s, s)  # navigates on the estimate
            for ev in self.follower.events[self._events_seen:]:
                msg = ev["message"]
                if ev["type"] == "waypoint" and self.sim.estimator:
                    # The autopilot judged this from its estimate; say where the drone REALLY was.
                    wx, wy = self.mission.waypoints[self.follower.next_wp - 1]
                    real = math.hypot(wx - s.pos_m[0], wy - s.pos_m[1])
                    msg = f"{msg[:-1]}, by its estimate. Really {real:.2f} m away."
                self.notices.append(msg)
                self.pilot.message = msg
            self._events_seen = len(self.follower.events)
            if self.follower.phase == "crashed":
                self._hit_wall(s)
            if self.follower.phase in ("landed", "crashed", "stuck"):
                self._end_mission(s)
            return sp
        crashed = self._check_terrain_impact(s) or self._check_openworld(s)
        self.pilot.attitude_mode = self.failsafe_active()
        sp = self.apply_failsafe(self.pilot.update(self.sim.estimate, dt_s, s))  # estimate decides; ground contact from truth
        if crashed:
            sp.armed = False
            self.pilot.mode = "idle"
        if self.mission and sp.armed and clearance_m(self.mission.obstacles, *(float(v) for v in s.pos_m)) < 0:
            sp.armed = False
            self.pilot.mode = "idle"
            self._hit_wall(s)
            msg = f"Hit an obstacle at ({s.pos_m[0]:.1f}, {s.pos_m[1]:.1f}). Motors stopped."
            self.pilot.message = msg
            self.notices.append(msg)
            self._crashed(s, "crash")
        elif sp.armed and not crashed:
            self._remember_safe_spot(s)
            self._last_vel = s.vel_m_s.copy()
        return sp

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

    @staticmethod
    def _hit_wall(state: State) -> None:
        """The obstacle stops the drone sideways (and stops it spinning); then it simply drops.
        A crude stand-in for a real impact, so the drone falls beside the wall instead of through it."""
        state.vel_m_s[:2] = 0.0
        state.rate_rad_s[:] = 0.0

    # ---- buttons ----

    def command(self, cmd: str, **args) -> str:
        if cmd == "course":
            return self.load_course(args.get("scenario") or None)
        if cmd == "race":
            return self.load_race(args.get("track") or None)
        if cmd == "auto_retry":  # 🎮 Play: back at a safe spot 2 s after a crash (Engineer: off, to look at the crash)
            self.auto_retry = bool(args.get("on", False))
            return ""
        if cmd == "terrain":
            return self.load_terrain(args.get("id") or None)
        if cmd == "openworld":
            return self.load_openworld(bool(args.get("on", True)))
        if cmd == "flow":
            return self.set_flow(str(args.get("method", "off")))
        if cmd == "loop":
            return self.set_loop(bool(args.get("on", True)))
        if cmd == "formation":
            return self.set_formation(args.get("count", 0), args.get("shape", "v"), args.get("spacing_m", 1.5), args.get("avoid", True))
        if cmd == "mission":
            return self.start_mission(str(args.get("planner", "astar")), args.get("cruise_speed_m_s"))
        if cmd == "lidar":
            return self.set_lidar(bool(args.get("enabled", False)))
        if cmd == "plan":
            return self.start_plan(args.get("spec") or {})
        if cmd == "precland":
            return self.start_precland(str(args.get("mode", "vision")))
        if cmd == "camera":
            return self.set_camera(bool(args.get("enabled", False)))
        if cmd == "agile":
            return self.start_agile(str(args.get("method", "geometric")), float(args.get("tilt_deg", 30.0)))
        if cmd == "sensors" and self.explore_phase in ("takeoff", "explore"):
            text = super().command(cmd, **args)
            est = getattr(self.sim.estimator, "kind", None)
            if self.explore_args["localisation"] == "slam" and est != "ekf":
                text += (" 🗺 Note: lidar scan matching (SLAM) needs the Kalman filter, so it is paused: without GPS the "
                         "position will now drift. Pick Kalman (EKF) again to bring it back.")
            return text
        if cmd == "weather":  # only what's given changes (two quick clicks mustn't undo each other)
            w = self.conditions.to_dict()
            w.update({k: v for k, v in args.items() if k in w})
            return self.set_weather(w["light"], w["fog_m"], w["rain"], w["led"])
        if cmd == "show":
            return self.start_show(str(args.get("action", "start")), args.get("n", 20), str(args.get("method", "hungarian")),
                                   args.get("program"))
        if cmd == "chase":
            return self.chase_command(str(args.get("action", "start")), args.get("kind"), args.get("method"), args.get("on"))
        if self.chase is not None and self.chase.mode == "follow" and (
                cmd in ("hover", "land", "target", "takeoff", "goto_point", "travel")
                or (cmd == "sticks" and any(float(args.get(k, 0)) for k in ("forward", "left", "up", "yaw")))):
            self._chase_take_over()
        if cmd == "delivery":
            return self.start_delivery(str(args.get("action", "start")))
        if cmd == "trail":
            return self.trail_command(str(args.get("action", "start")), args.get("chapter"))
        if cmd == "code":
            return self.code_command(str(args.get("action", "start")), args.get("level"), args.get("program"))
        if cmd == "fix":
            return self.fix_command(str(args.get("action", "start")), args.get("level"), args.get("value"))
        if cmd == "goto_point" and self.trail_locks_autopilot():
            return TRAIL_LOCKED
        if cmd == "travel_mode":
            return self.set_travel_mode(str(args.get("mode", "map")))
        if cmd == "travel":
            return self.start_travel(args.get("x_m"), args.get("y_m"), args.get("label"), mode=args.get("mode"))
        if cmd == "goto_point" and self.openworld:
            # in the open world, a spot further than the lidar map reaches = travel there over the top
            x, y = float(args.get("x_m", 0.0)), float(args.get("y_m", 0.0))
            if math.hypot(x - float(self.state.pos_m[0]), y - float(self.state.pos_m[1])) > GOTO_MAX_M:
                return self.start_travel(x, y)
        if self.travel is not None and (cmd in ("hover", "land", "target", "takeoff", "goto_point")
                                        or (cmd == "sticks" and any(float(args.get(k, 0)) for k in ("forward", "left", "up", "yaw")))):
            self.travel = None
            self.pilot.hover(self.sim.estimate)
            self.notices.append("🚁 You have the controls.")
        if cmd == "goto_point":
            return self.start_goto(args.get("x_m"), args.get("y_m"), str(args.get("mode", "3d")), args.get("safe_alt_m"))
        if cmd == "explore":
            return self.start_explore(str(args.get("world", "rooms")), str(args.get("local", "dwa")),
                                      str(args.get("localisation", "gps")), bool(args.get("movers", False)))
        if self.explore_phase in ("takeoff", "explore") and cmd in ("hover", "land", "target", "takeoff"):
            x, y, z = (float(v) for v in self.state.pos_m)
            self._end_explore(Setpoint(armed=True, alt_m=z, position_control=True, x_m=x, y_m=y), "stopped")
        if self.agile_phase is not None and cmd in ("hover", "land", "target", "takeoff"):
            x, y, z = (float(v) for v in self.state.pos_m)
            self._end_agile(Setpoint(armed=True, alt_m=z, position_control=True, x_m=x, y_m=y), finished=False)
        if self.prec_lander is not None and cmd in ("hover", "land", "target", "takeoff"):
            self.prec_lander = None
            if cmd != "takeoff":
                self.pilot.mode = "hover"
            self.notices.append("🎯 Precision landing cancelled: you have the controls.")
        if self.follower:
            if cmd == "takeoff":
                return "A mission is flying. Press Hover here or Land to take over."
            if cmd in ("hover", "land", "target"):
                self._take_over()
        return super().command(cmd, **args)

    def snapshot(self) -> dict:
        snap = super().snapshot()
        f = self.follower
        snap["mission"] = (
            {"planner": self.planner, "phase": "gps" if self.gps_settle_left_s() > 0 else f.phase, "next_wp": f.next_wp, "waypoints_total": len(f.m.waypoints) - 1}
            if f else None
        )  # fmt: skip
        snap["race"] = self.race.status(self.state.time_s) if self.race else None
        snap["fx"] = list(self.fx)  # ✨ the UI draws each new number once
        snap["purse"] = self.purse  # 🪙 coins in the wallet, ⭐ on the world map
        snap["why"] = self.why  # 💡 the latest "why did that happen?" card
        snap["code"] = self.code.snapshot() if self.code is not None else None
        snap["fix"] = self.repair.snapshot() if self.repair is not None else None
        snap["retry_in_s"] = round(max(0.0, self._retry_at_s - self.state.time_s), 1) if self._retry_at_s is not None else None
        snap["agile"] = self._agile_snapshot()
        snap["explore"] = self._explore_snapshot()
        snap["ground"] = self._ground_name()  # 🌍 what's under the drone in the open world
        snap["flow"] = self._flow_snapshot()
        snap["loop"] = self._loop_snapshot()
        b = self.sim.battery
        snap["show"] = self._show_snapshot()
        snap["weather"] = self.conditions.to_dict()
        snap["delivery"] = self.delivery.snapshot(100.0 * b.soc if b else None) if self.delivery else None
        snap["trail"] = self.trail.snapshot() if self.trail is not None else None
        snap["chase"] = self._chase_snapshot()
        snap["travel_mode"] = self.travel_mode
        snap["travel"] = self.travel.snapshot(*(float(v) for v in self.state.pos_m[:2]), self.state.time_s) if self.travel else None
        if self.openworld:
            snap["coins"] = {"score": self.coin_score, "got_n": len(self.coins_got), "version": self._coins_version}
            if self._coins_version != self._coins_sent:  # the collected list only when it changed
                snap["coins"]["got"] = sorted(self.coins_got)
                self._coins_sent = self._coins_version
        else:
            snap["coins"] = None
        if self.terrain:
            x, y, z = (float(v) for v in self.state.pos_m)
            snap["terrain_agl_m"] = round(z - self.terrain.height(x, y), 2)  # height above the ground below
        f_cam = getattr(self.follower, "camera", None)
        if f_cam is not None:
            survey = {"photos_taken": len(f_cam.photos), "on_line": f_cam.line is not None}
            if len(f_cam.photos) != self._photos_sent:  # the footprints only when a new photo was taken
                survey["photos"] = [[p["x_m"], p["y_m"], p["alt_m"], round(p["angle_rad"], 4)] for p in f_cam.photos]
                self._photos_sent = len(f_cam.photos)
            snap["survey"] = survey
        else:
            snap["survey"] = None
        lander = self.prec_lander or getattr(self.follower, "lander", None)
        if lander is not None and (self.prec_lander is not None or self.follower.phase == "land"):
            cam = lander.snapshot()
            if self.state.time_s - self._camera_sent_s < CAMERA_SEND_EVERY_S:
                cam["image"] = None  # the UI keeps the last picture
            else:
                self._camera_sent_s = self.state.time_s
            snap["camera"] = {**cam, "landing": True}
        elif self.camera_on and self._camera_img is not None:
            fresh = self.state.time_s - self._camera_sent_s >= CAMERA_SEND_EVERY_S
            if fresh:
                self._camera_sent_s = self.state.time_s
            snap["camera"] = {"landing": False, "image": image_b64(self._camera_img) if fresh else None,
                              "w": self._camera_img.shape[1], "h": self._camera_img.shape[0], "detection": None}
        else:
            snap["camera"] = None
        snap["no_fly"] = self._in_no_fly
        snap["cropmap_busy"] = self.cropmap_busy
        if self._cropmaps_version != self._cropmaps_sent:  # the maps go out once, when new
            snap["cropmaps"] = self.cropmaps
            self._cropmaps_sent = self._cropmaps_version
        snap["formation"] = self.formation.snapshot() if self.formation.count else None
        p = self.perception()
        ex_scan = self.explorer.last_scan if self.explorer is not None and self.explore_phase in ("takeoff", "explore") else None
        if ex_scan is not None:
            # The explorer's beams, in the lidar view's format (beam k at k x 5° from east): turn them by the yaw.
            origin, ranges, yaw = ex_scan
            shift = int(round(yaw / (2 * math.pi / len(ranges))))
            snap["lidar"] = {"origin": [round(v, 3) for v in origin], "ranges": [round(float(r), 2) for r in np.roll(ranges, shift)],
                             "range_m": 8.0, "map_version": 0, "cells": 0, "res_m": 0.2, "map": [], "replans": None}
        elif p is not None:
            key = (id(p.map), p.map.version)
            snap["lidar"] = p.snapshot(with_map=key != self._lidar_sent)  # the map only when it changed
            if snap["lidar"] is not None:
                snap["lidar"]["replans"] = getattr(self.follower, "replans", None)
                self._lidar_sent = key
        else:
            snap["lidar"] = None
        return snap
