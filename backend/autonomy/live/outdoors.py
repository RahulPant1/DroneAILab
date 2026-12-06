"""The 🌍 open world: ground + coins, 🚁 fly-me-there, 👁 flow / 🔁 loop closure cameras, 🌦 weather, ✨ the light show and 📦 deliveries.

Part of MissionSim (live/core.py): these methods use its state (self.sim, self.pilot, ...).
"""

from __future__ import annotations

import base64
import math
import time

import numpy as np

from backend.autonomy import avoid as avoidmod
from backend.games import wallet as walletmod
from backend.games.delivery import BATTERY as DELIVERY_BATTERY
from backend.games.delivery import Delivery
from backend.sim import terrain
from backend.sim.control import Setpoint
from backend.sim.physics import State
from backend.swarm import show as lightshow
from backend.vision import conditions as weathermod
from backend.vision import flow as flowcam
from backend.vision import places as placemem

from .. import travel as travelmod
from .. import openworld

from .consts import CAMERA_SEND_EVERY_S, TRAIL_LOCKED


class OutdoorsMixin:
    """The 🌍 open world: ground + coins, 🚁 fly-me-there, 👁 flow / 🔁 loop closure cameras, 🌦 weather, ✨ the light show and 📦 deliveries."""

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

    def _openworld_boxes(self, x: float, y: float, r_m: float) -> list:
        return [b for b, _ in openworld.boxes_near(x, y, r_m)] if self.openworld else []
