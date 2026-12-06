"""Missions in the live Fly view: a course (obstacles + waypoints) in the 3D world, and a mission autopilot.

With a course loaded:
  - you can fly it yourself (keyboard / buttons). Touching an obstacle stops the motors, like in the Lab.
  - "Fly mission" puts the drone on the start point, plans a route with the chosen planner, and lets the
    same MissionFollower as the Lab fly it, in real time. It navigates on the estimate (so with sensor
    noise on it can be fooled, like a real autopilot); crashes and ground contact use the truth. When it lands, crashes or gets stuck, the
    controls come back to you (stuck = it hovers where it is).
  - Hover / Land / Fly-to during a mission take over from the autopilot.

The class is split by topic into mixins (courses, outdoors, racing, adventure, play); this file has the
state, the 50 Hz loop (advance / next_setpoint), the WS commands and the snapshot.
"""

from __future__ import annotations

from collections import deque
import math
import time

import numpy as np

from backend.games import chase as chasemod
from backend.games import trail as trailmod
from backend.games import coding as codingmod
from backend.games import repair as repairmod
from backend.games.delivery import Delivery
from backend.games.race import Race
from backend.sim import terrain
from backend.sim.config import DroneConfig
from backend.sim.control import Setpoint
from backend.sim.physics import State
from backend.sim.pilot import Pilot
from backend.sim.runner import RealtimeSim
from backend.sim.terrain import Terrain
from backend.swarm import show as lightshow
from backend.vision import conditions as weathermod
from backend.vision import flow as flowcam
from backend.vision import places as placemem

from .. import travel as travelmod
from .. import openworld
from ..agile import TrackFollower, TrackPlan
from ..explore import Explorer
from ..follower import Mission, MissionFollower
from ..formation import Formation
from ..lidar import Perception, SenseFollower
from ..plan import CompiledPlan
from ..precland import PrecisionLander, image_b64, render
from ..world import clearance_m

from .consts import GOTO_MAX_M, CAMERA_SEND_EVERY_S, FLOW_BLIND_BELOW_M, RETRY_AFTER_S, FX_KEEP, TRAIL_LOCKED
from .courses import CoursesMixin
from .outdoors import OutdoorsMixin
from .racing import RacingMixin
from .adventure import AdventureMixin
from .play import PlayMixin


class MissionSim(CoursesMixin, OutdoorsMixin, RacingMixin, AdventureMixin, PlayMixin, RealtimeSim):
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

    def set_wind(self, speed_m_s, direction_deg, gust_m_s) -> str:
        msg = super().set_wind(speed_m_s, direction_deg, gust_m_s)
        self.formation.set_env(self.env)  # the wind blows on everyone
        return msg

    def failsafe_active(self) -> bool:
        """The GPS-loss failsafe, unless the camera is giving the EKF good measurements (like ArduPilot switching its
        position source to optical flow)."""
        if self.flow_nav is not None and self.flow_nav.healthy(self.state.time_s):
            return False
        if self.flow_nav is not None and self.sim.estimate.pos_m[2] < FLOW_BLIND_BELOW_M:
            return False  # just taking off / landing: too close for the camera to track, and not going anywhere yet
        return super().failsafe_active()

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
