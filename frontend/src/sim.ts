// Connection to the backend simulator (WebSocket) plus small REST helpers.
// Everything arrives in SI units and radians; components convert to degrees for display.

import { useEffect, useState, useSyncExternalStore } from 'react';

export type Vec3 = [number, number, number];
export type Quat = [number, number, number, number]; // [w, x, y, z], body -> world (ENU)

/** The EKF's view of itself (backend/sim/ekf.py health()). */
export interface EkfHealth {
  sigma: { pos_m: Vec3; vel_m_s: Vec3; att_rad: Vec3; gyro_bias_rad_s: Vec3 }; // 1 standard deviation
  gyro_bias_rad_s: Vec3; // the bias it has learnt
  test_ratio: Record<'gps_pos' | 'gps_vel' | 'baro' | 'compass', number>; // > 1 = reading rejected
  rejected: Record<string, number>;
  accepted: Record<string, number>;
  gps_resets: number;
  vel_resets: number;
}

export interface SimState {
  type: 'state';
  t_s: number;
  mode: 'idle' | 'takeoff' | 'hover' | 'land' | 'mission' | 'precland';
  time_scale: number; // ⏩ 1 = real time; 2, 4, 8 = faster
  paused: boolean;
  armed: boolean;
  on_ground: boolean;
  pos_m: Vec3;
  vel_m_s: Vec3;
  quat: Quat;
  euler_rad: Vec3; // roll, pitch, yaw
  rate_rad_s: Vec3;
  motor_pct: [number, number, number, number]; // FR, RL, FL, RR
  thrust_total_n: number;
  wind_m_s: Vec3; // the air's velocity right now (steady wind + gusts), world frame
  est_pos_m: Vec3 | null; // where the drone BELIEVES it is (sensor noise on), else null
  est_quat: Quat | null;
  gps_settle_left_s: number; // > 0: GPS still settling on the ground, take-off not allowed yet
  gps_outage: boolean; // no GPS fixes (only with sensor noise on)
  gps_lost_s: number; // how long the outage has lasted
  gps_glitch: boolean; // GPS fixes jump 5 m east (a bad fix)
  ekf: EkfHealth | null; // flying on the Kalman filter: its own uncertainty and how it judged each sensor
  failsafe: boolean; // GPS-loss failsafe active: holding level + altitude, NOT position
  failsafe_drag_n_s_m: number; // extra air drag while in failsafe (0 = real physics: it keeps coasting)
  failsafe_tilt_deg: number; // how far a full W/A/S/D press tilts the drone in failsafe
  setpoint: { x_m: number; y_m: number; alt_m: number; yaw_rad: number };
  message: string;
  mission: MissionStatus | null; // set while the mission autopilot is flying
  race: RaceStatus | null; // set while a rings-race track is loaded
  fx?: FxEvent[]; // ✨ recent effect events (each drawn once, by its number)
  retry_in_s?: number | null; // 🎮 Play: back at a safe spot in this many seconds
  purse?: { coins: number; stars: number }; // 🪙 wallet, ★ on the 🗺 world map
  why?: WhyCard | null; // 💡 the latest "why did that happen?" card
  code?: CodeState | null; // 🧩 a code-the-drone level
  fix?: FixState | null; // 🔧 a fix-the-drone level
  terrain_agl_m?: number; // 🏔 height above the ground below (only over terrain)
  ground: string | null; // 🌍 what's under the drone in the open world ("grass", "water", ...); null elsewhere
  cruise_m_s: number; // 🐇 how fast the keys fly
  flow: FlowStatus | null; // 👁 camera navigation (null = off)
  loop: LoopStatus | null; // 🔁 loop closure (null = off)
  travel: TravelStatus | null; // 🚁 "fly me there" autopilot (null = not travelling)
  travel_mode: 'map' | 'sense'; // 🗺 knows the world / 👁 eyes only (depth camera, no map)
  delivery: DeliveryStatus | null; // 📦 delivery missions (null = off)
  trail: TrailStatus | null; // 🗺 the adventure trail (null = off)
  chase: ChaseStatus | null; // 🎯 follow a moving target (null = off)
  show: ShowStatus | null; // ✨ a drone light show (null = none)
  weather: Weather; // 🌦 night / fog / rain (what the sensors get, and what you see)
  coins: { score: number; got_n: number; version: number; got?: string[] } | null; // 🪙 open world only
  agile: AgileStatus | null; // ✈ race autopilot flying (null = off)
  explore: ExploreStatus | null; // 🗺 autonomous exploration (kept after it ends, to show the map)
  formation: FormationStatus | null; // set while wingmen are flying with you
  sitl: SitlStatus | null; // the 🛰 ArduPilot panel (real ArduCopter SITL), null until it's used
  battery: BatteryStatus | null; // null = unlimited power (battery off)
  lidar: LidarStatus | null; // 📡 the lidar's latest scan (+ its map when it changed), null when off
  survey: SurveyStatus | null; // 🌾 a flight plan with a survey camera is flying
  camera: CameraStatus | null; // 📷 down camera (on demand, or while precision landing)
  no_fly: string | null; // name of the no-fly zone the drone is in right now
  cropmap_busy: boolean; // 🌱 stitching the last survey's photos
  cropmaps?: CropMap[]; // only in the frame where new maps became ready
}

/** 🌱 A stitched crop-health (NDVI) map of one field, and what was found on it. */
export interface CropMap {
  id: string;
  field: string;
  cell_m: number;
  bounds: [number, number, number, number]; // x0, x1, y0, y1 (m)
  w: number;
  h: number;
  image: string; // NDVI × 255 per cell, north up (0 = no photo)
  mapped_pct: number;
  field_ndvi: number | null;
  stressed_m2: number;
  photos: number;
  geotag_error_m: number | null;
  false_alarms: number;
  findings: { x_m: number; y_m: number; area_m2: number; mean_ndvi: number; min_ndvi: number; where: string; box: [number, number, number, number] }[];
  truth: { x_m: number; y_m: number; cause: string; area_m2: number; found: boolean; position_error_m: number | null }[];
}

/** A photo: where it was taken (x, y), from what height, and the survey line's direction (rad). */
export type Photo = [number, number, number, number];

export interface SurveyStatus {
  photos_taken: number;
  on_line: boolean; // the camera is triggering (flying a survey line)
  photos?: Photo[]; // only sent when a new photo was taken
}

/** The down camera's picture: grey-scale, w × h, base64 bytes (one per pixel); null = keep the last one. */
export interface CameraStatus {
  landing: boolean;
  image: string | null;
  w: number;
  h: number;
  detection: { u: number; v: number; pixels: number; box: [number, number, number, number] } | null;
  mode?: 'vision' | 'gps';
  state?: string;
  sightings?: number;
  seen?: boolean;
}

export interface SiteBox { name: string; x_min: number; x_max: number; y_min: number; y_max: number; height_m: number; why?: string }
/** 🌾 The farm map shared by surveys, the mission planner and precision landing. */
export interface Site {
  title: string;
  fields: { name: string; polygon: [number, number][]; crop: string }[];
  buildings: SiteBox[];
  no_fly: SiteBox[];
  pads: { name: string; x_m: number; y_m: number; size_m: number }[];
  places: { name: string; x_m: number; y_m: number }[];
  geofence_radius_m: number;
  ceiling_m: number;
}

export interface PlanTask { type: 'survey' | 'goto' | 'hover' | 'land'; field?: string; place?: string; seconds?: number; precision?: boolean }
export interface PlanSpec { tasks: PlanTask[]; altitude_m: number; speed_m_s: number; side_overlap_pct: number; front_overlap_pct?: number }
export interface PlanCheck { id: string; label: string; status: 'pass' | 'warn' | 'fail'; detail: string }
export interface SurveyInfo {
  field: string;
  polygon: [number, number][];
  lines: [[number, number], [number, number]][];
  line_spacing_m: number;
  photo_spacing_m: number;
  footprint_m: [number, number];
  gsd_cm: number;
  photos_estimate: number;
}
/** A compiled flight plan: route + safety checks (from the server; it re-checks before flying). */
export interface FlightPlan {
  ok: boolean;
  spec: PlanSpec;
  waypoints: [number, number][];
  labels: string[];
  route: [number, number][];
  land: { place: string; x_m: number; y_m: number; precision: boolean };
  surveys: SurveyInfo[];
  checks: PlanCheck[];
  estimate: { distance_m: number; time_s: number; energy_wh: number; battery_used_pct: number; battery_left_pct: number; photos: number };
}
export interface AiPlanReply {
  ok: boolean;
  error?: string;
  raw?: string;
  spec?: PlanSpec;
  plan?: FlightPlan;
  ai?: { understood: string; assumptions: string[]; not_on_map: string[]; left_out: string[] };
  unverified_numbers?: string[];
  model?: string;
  duration_s?: number;
}

/** A 360° 2D lidar scan at the drone's height, and the occupancy map it has built. */
export interface LidarStatus {
  origin: Vec3; // where the lidar really was when it scanned
  ranges: number[]; // distance per beam; beam i points at angle i * 360/len (0 = east, anticlockwise)
  range_m: number; // = no hit
  map_version: number;
  cells: number;
  res_m: number;
  map?: [number, number][]; // only sent when the map changed
  replans?: number | null;
}

/** LiPo battery while flying (🔋). Voltage sags under load; low -> fly home, critical -> land, empty -> motors stop. */
export interface BatteryStatus {
  voltage_v: number;
  cell_v: number;
  current_a: number;
  power_w: number;
  soc_pct: number;
  used_mah: number;
  capacity_mah: number;
  cells: number;
  time_left_s: number | null; // to the low-battery point, at the current draw
  status: 'ok' | 'low' | 'critical' | 'empty';
  drain_speedup: number;
  failsafe: null | 'rtl' | 'land' | 'empty';
}

/** Fault injection on real ArduPilot: what we broke, what should happen, what did. */
export interface FaultInfo {
  id: string;
  title: string;
  injected: string;
  expected: string;
  kind: 'safety' | 'limitation';
  frame: string;
}
export interface FaultResult extends Omit<FaultInfo, 'id'> {
  id: string;
  observed: string;
  verdict: 'PASS' | 'FAIL' | 'CONFIRMED' | 'NOT REPRODUCED' | 'ERROR' | 'not run';
  metrics: Record<string, number | boolean | null>;
  events: [number, string][]; // (seconds after the fault, what happened)
  wall_s: number;
  log: string | null; // the flight's ArduPilot log id, for the 🩺 Logs tab
}

/** One 'fly 10 m north' step, for the ArduPilot vs DroneLab comparison. */
export interface StepRun {
  t_s: number[];
  north_m: number[];
  rise_s: number | null; // 10% -> 90% of the distance
  overshoot_m: number;
  settle_s: number | null; // stays within 0.2 m from here on (null = not within the window)
  peak_speed_m_s: number | null;
  max_gap_s?: number; // largest hole in the recording (ArduPilot only); > 0.3 s = numbers unreliable
}

/** Real ArduCopter flight code running in SITL, shown next to your drone. Positions are ENU, already
 *  shifted onto ArduPilot's own pad (pad_m); local_m is relative to that pad. */
export interface SitlStatus {
  state: 'off' | 'starting' | 'waiting_gps' | 'ready' | 'error';
  message: string;
  action: string | null; // what it's doing right now ("take-off", "mission", ...)
  log: string[]; // the autopilot's own recent messages
  pad_m: [number, number];
  speedup: number;
  compare: { distance_m: number; ardupilot: StepRun; dronelab: StepRun } | null;
  fault_result: FaultResult | null; // the last fault-injection run
  plan_result: { running: boolean; coverage_pct: number | null; photos_taken?: number; photos: Photo[]; flight_time_s?: number; landing_error_m?: number; land_place?: string } | null;
  truth_m?: Vec3; // where the simulator says it REALLY is (pos_m is what ArduPilot's EKF believes)
  mode?: string; // ArduCopter flight mode: STABILIZE, GUIDED, AUTO, RTL, LAND...
  armed?: boolean;
  gps_fix?: number; // 3 = 3D fix
  sats?: number;
  ekf_ok?: boolean;
  t_s?: number;
  pos_m?: Vec3;
  local_m?: Vec3;
  vel_m_s?: Vec3;
  quat?: Quat;
  euler_rad?: Vec3;
  heading_deg?: number; // compass: 0 = north, clockwise
  motor_pct?: number[];
}

/** Multi-drone formation: wingmen that follow your drone. */
export interface FormationStatus {
  count: number;
  shape: 'v' | 'line' | 'column';
  spacing_m: number;
  avoid: boolean;
  min_gap_m: number | null; // closest centre-to-centre distance between any two drones in the air (< 0.6 = touching)
  wingmen: { pos_m: Vec3; quat: Quat; motor_pct: number[]; crashed: boolean; breaking: boolean }[];
}

/** One upright hoop of the rings race (fly through it toward heading_deg: 0 = east, 90 = north). */
export interface Ring {
  x_m: number;
  y_m: number;
  z_m: number;
  heading_deg: number;
  radius_m: number;
}

/** A rings-race track loaded into the live sim: drawn in the 3D view. */
/** 💡 One real fact from your own flight (backend/games/why.py). */
export interface WhyCard { n: number; icon: string; title: string; short: string; text: string; try: string; lesson: string }
/** 🧩 backend/games/coding.py CodeGame.snapshot */
export interface CodeState {
  level: string; icon: string; title: string; goal: string; hint: string; par: number; best_blocks: number; best: number;
  status: 'idle' | 'running' | 'done' | 'error' | 'stopped'; step: number[] | null; message: string;
  result: { finished: boolean; stars: number; blocks: number; par: number; best_blocks: number; repeat: boolean; missed_ring: number | null; new_best: boolean } | null;
}
/** 🔧 backend/games/repair.py RepairGame.snapshot */
export interface FixState {
  level: string; icon: string; title: string; story: string; label: string; unit: string; lo: number; hi: number; step: number;
  broken: number; value: number; phase: 'idle' | 'takeoff' | 'move' | 'landing'; tries: number; fixed: boolean; stars: number; best: number;
  target: [number, number]; wind_m_s: number;
  result: { passed: boolean; way: 'up' | 'down' | null; headline: string; detail: string; tries: number; stars: number;
    graph: { label: string; unit: string; t: number[]; v: number[]; goal: number } } | null;
}

export interface RaceTrack {
  id: string;
  title: string;
  tip: string;
  start: [number, number];
  rings: Ring[];
  pad?: [number, number] | null; // 🏫 land here after the rings to finish
  stars_s?: [number, number] | null; // ★★ / ★★★ at or under these times (finishing = ★)
  code?: boolean; // 🧩 a code-the-drone course (flown by a program)
  autopilot?: { method: string; path: [number, number, number][] }; // ✈ the last planned trajectory, drawn in 3D
}

/** ✈ Race autopilot, in every state frame while it flies. */
/** 🗺 Autonomous exploration (backend/autonomy/explore.py). */
export interface ExploreMap {
  x0: number; // world position of cell (0, 0)'s corner
  y0: number;
  res: number; // cell size (m)
  nx: number;
  ny: number;
  cells: string; // base64 bytes, ny rows of nx: 0 unknown, 1 free, 2 wall
}
export interface RouteEnergy { length_m: number; climb_m: number; descent_m: number; energy_j: number; top_m: number }
export interface GotoRoute { mode: string; chosen: 'over' | 'around'; route?: RouteEnergy; over: RouteEnergy | null; around: RouteEnergy | null }
export type GotoMode = 'flat' | 'over' | '3d';

export interface ExploreStatus {
  world: string;
  local: string;
  localisation: string;
  movers: boolean;
  phase: 'takeoff' | 'explore' | 'done' | 'crashed' | 'stopped' | 'arrived' | 'unreachable';
  coverage: number; // 0..1 of the real floor
  est_err_m: number; // estimate vs truth (only the simulator knows)
  scan_matches: number;
  brakes: number;
  goals: number;
  path: [number, number][];
  goal: [number, number] | null;
  target: [number, number] | null; // 📍 a clicked spot it is flying to
  people: [number, number, number][]; // where people really are: x, y, size
  tracked: [number, number, number, number][]; // what the drone thinks is moving: x, y, vx, vy
  map?: ExploreMap; // only every 0.5 s
  path_alt: number[] | null; // 🧗 height (m) at each path point (go-to over things)
  goto_mode: 'flat' | 'over' | '3d' | null;
  alt_cmd: number;
  route: GotoRoute | null;
  cloud: [number, number, number][] | null; // the 3D lidar's latest hits (x, y, z)
}

export interface AgileStatus {
  method: string; // waypoints | pid_ff | geometric
  phase: 'climb' | 'fly';
  t_s: number | null; // time into the lap
  duration_s: number | null; // the trajectory's length (null for waypoints)
  error_m: number | null; // distance from where the plan says to be now
  rings_passed: number;
}

/** ✨ [number, kind, x, y, z, quiet]: kind coin | star | ring | crash | splash | finish | best | respawn;
 *  quiet = the game already plays its own sound for it. */
export type FxEvent = [number, string, number, number, number, boolean];

/** Live race numbers, in every state frame. */
export interface RaceStatus {
  next_ring: number; // index of the ring to fly through next (= total when finished)
  total: number;
  time_s: number;
  running: boolean;
  finished: boolean;
  new_best: boolean;
  best_s: number | null;
  land?: boolean; // 🛬 every ring done: now land on the pad
  stars?: number; // ★ earned by this lap (0 until a counted finish)
}

export interface MissionStatus {
  planner: string;
  phase: 'gps' | 'takeoff' | 'cruise' | 'land' | 'landed' | 'crashed' | 'stuck';
  next_wp: number;
  waypoints_total: number;
}

export interface CourseBox {
  x_min: number;
  x_max: number;
  y_min: number;
  y_max: number;
  height_m: number;
}

/** A mission course loaded into the live sim: drawn in the 3D view. */
export interface Course {
  id: string;
  title: string;
  waypoints: [number, number][];
  obstacles: CourseBox[];
  cruise_alt_m: number;
  safety_zone_m: number; // drone radius + safety margin: A* keeps the drone's centre outside this
  route: [number, number][] | null; // planned route of the current mission (null = none yet)
  planner: string | null;
  site?: Site; // 🌾 the farm (fields, no-fly zones, pads...)
  plan?: FlightPlan | null; // the flight plan being flown on the farm
  footprint_per_m?: [number, number]; // photo footprint (across, along) per metre of height
  explore?: boolean; // 🗺 an exploration world: walls drawn see-through, no keep-out lines
}

export interface Derived {
  weight_n: number;
  thrust_to_weight: number;
  hover_throttle_pct: number;
  inertia_kg_m2: Vec3;
}

export interface DroneConfig {
  name: string;
  mass_kg: number;
  arm_length_m: number;
  motor_max_thrust_n: number;
  motor_max_speed_rad_s: number;
  motor_time_constant_s: number;
  motor_torque_per_thrust_m: number;
  drag_linear_n_s_m: number;
  drag_quadratic_n_s2_m2: number;
  angular_drag_nm_s_rad: number;
  gains: Record<string, number>;
  derived?: Derived;
}

export interface LogEntry {
  kind: 'info' | 'error';
  text: string;
  at: number;
}

/** 👁 Camera navigation (backend/vision/flow.py): the flow camera's last match and picture. */
export interface FlowStatus {
  method: 'flow' | 'keyframe';
  ok: boolean; // a measurement went into the EKF in the last 0.5 s
  quality: number; // match quality (peak-to-sidelobe ratio)
  quality_min: number;
  range_m: number | null; // distance to the ground along the camera's axis
  height_source: 'rangefinder' | 'baro';
  shift_px: [number, number];
  vel_m_s: [number, number]; // optical flow: the measured velocity (east, north)
  used_pct: number;
  gain?: number; // the camera's auto-exposure gain (it climbs at night, and the noise with it)
  image: string | null; // 64 × 64 grey bytes, about 5 times a second (null = keep the last one)
  w?: number;
  h?: number;
}

/** 🌦 Conditions (backend/vision/conditions.py). */
export interface Weather { light: 'day' | 'dusk' | 'night'; fog_m: number | null; rain: 'none' | 'light' | 'heavy'; led: boolean }
export const CLEAR_WEATHER: Weather = { light: 'day', fog_m: null, rain: 'none', led: false };

/** ✨ A drone light show (backend/swarm/show.py). */
export interface ShowStatus {
  n: number;
  method: 'hungarian' | 'greedy' | 'random';
  t_s: number;
  total_s: number;
  scene: string;
  scene_index: number;
  scenes: string[];
  done: boolean;
  pos: [number, number, number][];
  colours: string[];
  crashed: number[];
  collisions: number;
  min_sep_m: number | null;
  planned_min_m: number;
  paths: number[][] | null; // [x0,y0,z0,x1,y1,z1] per drone, only when the picture changes
}

/** 📦 Deliveries (backend/games/delivery.py). */
export interface DeliveryPlace { id: string; name: string; x_m: number; y_m: number; kind: 'depot' | 'landmark' | 'village' }
export interface DeliveryInfo {
  places: DeliveryPlace[];
  zones: { name: string; x_m: number; y_m: number; radius_m: number }[];
  pad_radius_m: number;
  pad_height_m: number;
}
export interface DeliveryJob {
  number: number;
  pickup: DeliveryPlace;
  dropoff: DeliveryPlace;
  weight_kg: number;
  wind_m_s: number;
  wind_from_deg: number;
  route_m: number;
  reward: number;
  heavy: boolean;
  energy_pct?: number;
}
export interface DeliveryStatus {
  phase: string; // offer | loading_at_depot | to_pickup | to_dropoff | delivered
  score: number;
  delivered: number;
  best: number;
  offer: DeliveryJob | null;
  checks: { id: string; status: 'pass' | 'warn' | 'fail'; label: string; detail: string }[];
  job: DeliveryJob | null;
  target: DeliveryPlace | null;
  carrying_kg: number;
  hold: number; // 0-1: how long it has held still over the pad
  zone: string | null; // inside this village centre right now
  zone_entries: number;
  house_passes: number;
}

/** 🗺 The adventure trail (backend/games/trail.py). Positions are null for hidden steps until they show up. */
export interface TrailStepInfo {
  kind: 'gate' | 'balloon' | 'reach' | 'road' | 'shore' | 'land';
  label: string;
  hidden: boolean;
  x_m: number | null;
  y_m: number | null;
  z_m: number | null;
  heading_deg: number; // gate: the way through (sim angle: 0 = east, 90 = north)
  radius_m: number;
}
export interface TrailChapterInfo {
  id: string;
  n: number;
  icon: string;
  title: string;
  skill: string;
  stars: number;
  best_s: number | null;
  locked: boolean;
  start: [number, number];
}
export interface TrailInfo {
  chapters: TrailChapterInfo[];
  chapter: {
    id: string; n: number; icon: string; title: string; skill: string; story: string; tip: string;
    hide: ('minimap' | 'beacons')[]; ribbon: boolean; start: [number, number]; par_s: number; route_m: number;
    wind: { speed_m_s: number; from_deg: number; gust_m_s: number } | null;
    steps: TrailStepInfo[];
    zones: { name: string; x_m: number; y_m: number; radius_m: number }[];
    setup: { battery?: [number, number]; sensors?: string; flow?: string; gps?: boolean; weather?: Partial<Weather>; precland?: boolean };
  };
  pop_m: number;
}
/** 🎯 Chase (backend/games/chase.py + autonomy/tracking.py): a target on the roads, the drone's camera, its tracker. */
export interface ChaseStatus {
  kind: 'walker' | 'bike' | 'car';
  icon: string;
  name: string;
  phase: 'intro' | 'on' | 'done';
  mode: 'you' | 'follow';
  method: 'chase' | 'ff';
  spotlight: boolean;
  time_s: number;
  round_s: number;
  in_view_pct: number;
  seen: boolean; // the camera sees it in the last picture
  too_close_n: number;
  standoff_m: number;
  distance_m: number; // TRUE horizontal distance drone -> target
  target: { kind: string; x_m: number; y_m: number; heading_rad: number; speed_m_s: number; size_m: [number, number, number] };
  events: [number, string, string][]; // go | found | lost | close | finish
  debrief: { kind: string; pct: number; stars: number; counts: boolean; new_best: boolean; best_pct: number | null; reason: string; facts: string[]; time_s: number } | null;
  used_autopilot: boolean;
  gimbal_pitch_deg: number;
  gain: number;
  det_box: [number, number, number, number] | null; // the detection in camera pixels: x0, y0, x1, y1
  cam_w: number;
  cam_h: number;
  image: string | null; // base64 RGB bytes cam_w × cam_h × 3, ~4 times a second (null = keep the last one)
  tracker: { state: 'searching' | 'tracking' | 'coasting' | 'lost'; x_m?: number; y_m?: number; vel_m_s?: [number, number]; sigma_m?: number; err_m?: number; pred?: [number, number][] };
}
export interface TrailStar { name: string; got: boolean; why: string }
export interface TrailDebrief {
  chapter: string; title: string; icon: string; skill: string; stars: TrailStar[]; n_stars: number; new_best: boolean;
  facts: string[]; time_s: number; par_s: number; last: boolean;
}
export interface TrailStatus {
  chapter: string;
  n: number;
  of: number;
  phase: 'intro' | 'flying' | 'crashed' | 'debrief' | 'done';
  step_i: number;
  steps_n: number;
  time_s: number;
  crashes: number;
  help_used: boolean;
  zone_entries: number;
  zone: string | null;
  checkpoint: string;
  events: [number, string, string][]; // [seq, kind, text]: gate | pop | reveal | reach | road | land | crash | zone | help | chapter | finish | ceiling | shore
  respawn_in_s: number | null;
  debrief: TrailDebrief | null;
  step: {
    kind: TrailStepInfo['kind'];
    label: string;
    say: string;
    revealed: boolean;
    target: Vec3 | null; // null while hidden
    heading_deg: number;
    radius_m: number;
    leg: { bearing_deg: number; distance_m: number; flown_m: number; off_line_m: number } | null; // a compass leg
  } | null;
}

/** 🚁 Travel (backend/autonomy/travel.py): climb to a safe height, fly there, come down. */
export interface TravelStatus {
  label: string;
  phase: 'climb' | 'cruise' | 'descend' | 'arrived';
  goal: [number, number];
  route: [number, number][];
  cruise_alt_m: number;
  tallest: string | null;
  remaining_m: number;
  eta_s: number;
  speed_m_s: number;
  detours: string[];
  seconds: number;
  sense?: SenseStatus; // 👁 eyes-only travel (backend/autonomy/avoid.py)
}

/** 👁 Eyes-only travel: the forward depth camera, what it decided, what it remembers seeing. */
export interface SenseStatus {
  mode: 'sense' | 'blind';
  state: 'cruise' | 'over' | 'peek' | 'round' | 'stuck' | 'failed';
  msg: string;
  reach_m: number; // how far the camera sees in this weather
  free_m: number | null; // clear distance along where it's flying (null = nothing seen in the way)
  heading_deg: number | null;
  image: string | null; // base64 bytes w × h, near = bright (~4 Hz; null = keep the last)
  points: [number, number, number][] | null; // remembered obstacle cubes (only when changed; null = keep)
  w: number;
  h: number;
}

/** 🔁 Loop closure (backend/vision/places.py): places remembered, loops closed. */
export interface LoopStatus {
  places: number;
  closures: number;
  attempts: number;
  rejected: number;
  last_fix_m: number | null;
  version: number;
  links: [number, number, number, number][]; // where it was when it recognised a place (x, y), and that place (x, y)
  path?: [number, number][]; // the remembered (corrected) path, only when it changed
}

/** 🌍 The open world (backend/autonomy/openworld.py): sizes, surface names and the landmarks to find. */
export interface Landmark { id: string; name: string; icon: string; x_m: number; y_m: number; height_m: number }
export interface OpenWorldInfo {
  seed: number;
  chunk_m: number;
  cell_m: number;
  cells: number;
  range_m: number;
  surfaces: string[];
  landmarks: Landmark[];
}
/** One chunk: surface codes (cells × cells bytes, row 0 = south), trees [x, y, h, crown r, shade],
 *  houses [x, y, w (east), d (north), wall h, roof h, colour 0-1, ridge east-west 1/0]. */
export interface OwChunk { cx: number; cy: number; surface: string; trees: number[][]; houses: number[][]; coins: [string, number, number, number, number][] }

/** 🏔 Hills or a real downloaded place (backend/sim/terrain.py). Heights in m above home, rows south -> north. */
export interface TerrainImageTile { file: string; x_min_m: number; x_max_m: number; y_min_m: number; y_max_m: number }
export interface TerrainInfo {
  id: string; title: string; rows: number; cols: number;
  x_min_m: number; y_min_m: number; cell_m: number; width_m: number; depth_m: number;
  min_m: number; max_m: number; heights_b64: string;
  image: { tiles: TerrainImageTile[]; metres_per_pixel: number } | null;
  attribution: string; info: Record<string, unknown>;
}

export type Scenery = 'real' | 'simple';
function loadScenery(): Scenery {
  try {
    const v = localStorage.getItem('dronelab.scenery');
    return v === 'simple' ? 'simple' : 'real';
  } catch {
    return 'real';
  }
}

type Status = 'connecting' | 'open' | 'closed';
type Listener = () => void;

class SimConnection {
  latest: SimState | null = null;
  config: DroneConfig | null = null;
  course: Course | null = null;
  race: RaceTrack | null = null;
  terrain: TerrainInfo | null = null; // 🏔 hills / a real place (null = flat ground)
  openworld: OpenWorldInfo | null = null; // 🌍 the endless countryside (null = off)
  loopPath: [number, number][] = []; // 🔁 the remembered path (kept between the frames that carry it)
  coinsGot: Set<string> = new Set();
  delivery: DeliveryInfo | null = null; // 📦 pads and no-fly zones (sent once)
  trail: TrailInfo | null = null; // 🗺 the trail's chapters and what to draw (sent when the chapter changes)
  showOn = false; // ✨ a light show is on: the world turns to night
  weather: Weather = CLEAR_WEATHER; // 🌦 (UI-level copy: the 3D world re-renders only when it changes)
  showPaths: number[][] = []; // the current move's plan lines (kept between the frames that carry them)
  showViewPending = false; // set when a show starts: the camera moves to the spectators' spot // 🪙 collected coins (ids), kept between the frames that carry the list
  scenery: Scenery = loadScenery(); // 🌳 grass, sky, trees and shadows, or the plain grid
  cropmaps: CropMap[] = []; // 🌱 from the last survey flown live
  voice: VoiceReply | null = null; // 🎙 the last voice / typed command's answer (seq goes up with each)
  voiceSeq = 0;
  clickToGo = false;
  gotoMode: GotoMode = '3d'; // 🧗 how a click-to-go may use height
  gotoSafeAlt = 8; // m, for 'over'
  goto(x: number, y: number): void {
    this.send('goto_point', { x_m: x, y_m: y, mode: this.gotoMode, safe_alt_m: this.gotoSafeAlt });
  } // 🔧 Engineer: clicking the ground sends the drone there (always on in 🎮 Play)
  status: Status = 'connecting';
  log: LogEntry[] = [];
  version = 0; // bumps on config / status / log changes (not on every state frame)

  private ws: WebSocket | null = null;
  private stateListeners = new Set<Listener>();
  private uiListeners = new Set<Listener>();

  connect(): void {
    const proto = location.protocol === 'https:' ? 'wss' : 'ws';
    const ws = new WebSocket(`${proto}://${location.host}/ws/sim`);
    this.ws = ws;
    this.setStatus('connecting');
    ws.onopen = () => this.setStatus('open');
    ws.onclose = () => {
      this.setStatus('closed');
      window.setTimeout(() => this.connect(), 2000); // backend restarted? try again
    };
    ws.onmessage = (event) => {
      const msg = JSON.parse(event.data);
      if (msg.type === 'state') {
        this.latest = msg as SimState;
        if (msg.coins?.got) this.coinsGot = new Set(msg.coins.got as string[]);
        if (msg.show?.paths) this.showPaths = msg.show.paths;
        if (msg.weather && JSON.stringify(msg.weather) !== JSON.stringify(this.weather)) {
          this.weather = msg.weather as Weather;
          this.bump();
        }
        if (!!msg.show !== this.showOn) {
          this.showOn = !!msg.show;
          if (this.showOn) this.showViewPending = true;
          this.bump();
        }
        if (!msg.loop) this.loopPath = [];
        else if (msg.loop.path) this.loopPath = msg.loop.path;
        if (msg.cropmaps) {
          this.cropmaps = msg.cropmaps as CropMap[];
          this.bump();
        }
        this.stateListeners.forEach((fn) => fn());
        return;
      }
      if (msg.type === 'voice') {
        this.voice = msg as VoiceReply;
        this.voiceSeq += 1;
        this.addLog('info', `🎙 “${msg.heard}” → ${msg.say}`);
        this.bump();
        return;
      }
      if (msg.type === 'config') this.config = msg.config as DroneConfig;
      if (msg.course !== undefined) this.course = msg.course as Course | null;
      if (msg.race !== undefined) this.race = msg.race as RaceTrack | null;
      if (msg.terrain !== undefined) this.terrain = msg.terrain as TerrainInfo | null;
      if (msg.openworld !== undefined) {
        const ow = msg.openworld as OpenWorldInfo | null;
        // keep the same object when nothing changed (a new one would make the 3D world reload all its chunks)
        if (!ow || !this.openworld || JSON.stringify(ow) !== JSON.stringify(this.openworld)) this.openworld = ow;
      }
      if (msg.delivery !== undefined) this.delivery = msg.delivery as DeliveryInfo | null;
      if (msg.trail !== undefined) this.trail = msg.trail as TrailInfo | null;
      if (msg.message) this.addLog(msg.type === 'error' ? 'error' : 'info', msg.message);
      this.bump();
    };
  }

  setScenery(v: Scenery): void {
    this.scenery = v;
    try {
      localStorage.setItem('dronelab.scenery', v);
    } catch {
      /* private window: just not remembered */
    }
    this.bump();
  }

  send(cmd: string, args: Record<string, unknown> = {}): void {
    if (this.ws?.readyState === WebSocket.OPEN) this.ws.send(JSON.stringify({ cmd, ...args }));
  }

  subscribeState(fn: Listener): () => void {
    this.stateListeners.add(fn);
    return () => this.stateListeners.delete(fn);
  }

  subscribeUi = (fn: Listener): (() => void) => {
    this.uiListeners.add(fn);
    return () => this.uiListeners.delete(fn);
  };

  private addLog(kind: LogEntry['kind'], text: string): void {
    this.log = [...this.log.slice(-19), { kind, text, at: Date.now() }];
  }

  private setStatus(status: Status): void {
    this.status = status;
    this.bump();
  }

  private bump(): void {
    this.version++;
    this.uiListeners.forEach((fn) => fn());
  }
}

export const sim = new SimConnection();

/** Re-render when config, connection status or the message log change. */
export function useSimUi(): SimConnection {
  useSyncExternalStore(sim.subscribeUi, () => sim.version);
  return sim;
}

/** The latest sim state, refreshed at most `hz` times per second (cheap for text panels). */
export function useThrottledState(hz = 10): SimState | null {
  const [state, setState] = useState<SimState | null>(sim.latest);
  useEffect(() => {
    const id = window.setInterval(() => setState(sim.latest), 1000 / hz);
    return () => window.clearInterval(id);
  }, [hz]);
  return state;
}

// ---- REST ----

export interface PresetsResponse {
  presets: Record<string, DroneConfig>;
  limits: Record<string, [number, number]>;
  gain_limits: Record<string, [number, number]>;
}

export interface Health {
  sim: string;
  llm: 'ok' | 'offline';
  model: string;
}

async function getJson<T>(url: string, init?: RequestInit): Promise<T> {
  const resp = await fetch(url, init);
  if (!resp.ok) throw new Error(`${url}: HTTP ${resp.status}`);
  return resp.json() as Promise<T>;
}

/** POST JSON; on an error status, throw the server's plain-English `detail`. */
async function postJson<T>(url: string, body: unknown): Promise<T> {
  const resp = await fetch(url, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) });
  if (!resp.ok) {
    let detail = `HTTP ${resp.status}`;
    try {
      detail = (await resp.json()).detail ?? detail;
    } catch {
      /* not JSON */
    }
    throw new Error(detail);
  }
  return resp.json() as Promise<T>;
}

/** 🎙 What the drone answered to a voice (or typed) command. */
export interface VoiceReply {
  heard: string;
  say: string; // spoken back
  source: 'quick' | 'ai' | 'error';
  pending: boolean; // waiting for "go"
  actions: string[];
  short?: string | null; // a one-or-two-word answer to speak for instant commands ("Left!")
}

export const api = {
  voiceWarmup: () => fetch('/api/voice/warmup', { method: 'POST' }).catch(() => undefined),
  voiceStatus: () => getJson<{ available: boolean; detail: string; loaded: boolean }>('/api/voice/status'),
  voiceTranscribe: async (audio: Blob): Promise<{ text: string; seconds: number }> => {
    const r = await fetch('/api/voice/transcribe', { method: 'POST', body: audio, headers: { 'Content-Type': audio.type || 'audio/webm' } });
    if (!r.ok) throw new Error((await r.json().catch(() => null))?.detail ?? `HTTP ${r.status}`);
    return r.json();
  },
  health: () => getJson<Health>('/api/health'),
  presets: () => getJson<PresetsResponse>('/api/presets'),
  scenarios: () => getJson<{ planners: string[]; scenarios: Record<string, { title: string }> }>('/api/missions/scenarios'),
  sitlFaults: () => getJson<{ faults: FaultInfo[] }>('/api/sitl/faults'),
  raceTracks: () => getJson<{ tracks: Record<string, { title: string; tip: string; rings: number; best_s: number | null }> }>('/api/race/tracks'),
  learn: (slug: string) => getJson<{ markdown: string }>(`/api/learn/${slug}`),
  site: () => getJson<Site>('/api/site'),
  compilePlan: (spec: PlanSpec, battery?: { cells: number; capacity_mah: number }) => postJson<FlightPlan>('/api/plan/compile', { spec, battery }),
  cropReport: (id: string) => postJson<{ answer: string; model: string; unverified_numbers: string[]; duration_s: number }>('/api/crop/report', { id }),
  aiPlan: (request: string, battery?: { cells: number; capacity_mah: number }) => postJson<AiPlanReply>('/api/ai/plan', { request, battery }),
  validate: (config: DroneConfig) =>
    getJson<{ valid: boolean; problems: string[]; derived: Derived | null }>('/api/config/validate', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ config }),
    }),
};

export const RAD_TO_DEG = 180 / Math.PI;

const COMPASS = ['east', 'north-east', 'north', 'north-west', 'west', 'south-west', 'south', 'south-east'];
/** 'east', 'north', … for a direction in degrees (0 = east, 90 = north: the sim's ENU convention). */
export function compassName(deg: number): string {
  return COMPASS[Math.round((((deg % 360) + 360) % 360) / 45) % 8];
}
export const GRAVITY_M_S2 = 9.81;
