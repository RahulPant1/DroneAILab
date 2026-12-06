// 3D view. The sim uses ENU (x east, y north, z UP); three.js uses y up.
// We put everything inside one group rotated -90° about x, so inside it we can use ENU
// coordinates and the sim's quaternion directly. The ground grid lives outside that group.
//
// Rendering is on demand: a frame is drawn only when a new sim state arrives (~30 Hz)
// or the camera is dragged, and nothing is drawn while the browser tab is hidden.

import { DizzyStars, FxLayer, emoteRoll } from './Fx';
import { LookTrail, ToyHat, Underglow } from './Looks';
import { FixTarget } from './Lessons';
import { PAINT, showroom, useLooks } from './looks';
import { Grid, OrbitControls } from '@react-three/drei';
import { Canvas, useFrame, useThree } from '@react-three/fiber';
import { useEffect, useMemo, useRef } from 'react';
import * as THREE from 'three';
import CourseView, { courseBounds } from './CourseView';
import World from './World';
import ExploreView from './ExploreView';
import FarmView, { siteBounds } from './FarmView';
import Label from './Label3D';
import LoopView from './LoopView';
import { sceneCanvas } from './recorder';
import { RecordButton } from './Recordings';
import ShowView from './ShowView';
import { DroneLight, Rain } from './Weather';
import RaceView, { raceBounds } from './RaceView';
import { sim, useSimUi, type Vec3 } from './sim';

const ENU_TO_THREE: [number, number, number] = [-Math.PI / 2, 0, 0];

function enuToThree(p: Vec3, out = new THREE.Vector3()): THREE.Vector3 {
  return out.set(p[0], p[2], -p[1]);
}

/** Ask for a redraw whenever new state arrives, unless the tab is hidden. */
function RedrawOnState() {
  const invalidate = useThree((s) => s.invalidate);
  useEffect(() => sim.subscribeState(() => !document.hidden && invalidate()), [invalidate]);
  return null;
}

// Motor order FR, RL, FL, RR (matches backend physics.py). Positions in units of L/sqrt(2).
const MOTORS: { x: number; y: number; front: boolean }[] = [
  { x: 1, y: -1, front: true },
  { x: -1, y: 1, front: false },
  { x: 1, y: 1, front: true },
  { x: -1, y: -1, front: false },
];

/** Where a drone is and how it's turned, for drawing it. */
interface Pose {
  pos_m: Vec3;
  quat: [number, number, number, number];
  motor_pct: number[];
  crashed?: boolean;
}

const WINGMAN_COLORS = ['#ffd166', '#06d6a0', '#c77dff', '#f4a261'];

/** One quadcopter. `pick` says where it is right now (null = don't draw it). Your drone is light grey;
 *  wingmen get their own body colour and a number above them. */
function Drone({ armLength, pick, body = '#d8dee9', label, toy = false }: { armLength: number; pick: () => Pose | null | undefined; body?: string; label?: string; toy?: boolean }) {
  const outer = useRef<THREE.Group>(null!); // follows the position only (so the label stays upright)
  const group = useRef<THREE.Group>(null!); // also turns with the drone
  const mood = useRef<THREE.Group>(null!); // 🎮 toy only: the happy flip (an extra roll, looks only)
  const bodyMat = useRef<THREE.MeshStandardMaterial>(null!);
  const rotorMats = useRef<(THREE.MeshStandardMaterial | null)[]>([]);
  const a = armLength / Math.SQRT2;
  const rotorRadius = 0.45 * armLength;
  const looks = useLooks(); // 🏪 the toy's paint (Play only)
  const paint = toy ? PAINT[looks.paint] ?? PAINT.paint_classic : null;
  const bodyColor = paint?.color ?? body;

  useFrame(() => {
    const s = pick();
    outer.current.visible = !!s;
    if (!s) return;
    outer.current.position.set(s.pos_m[0], s.pos_m[1], s.pos_m[2]);
    const [w, x, y, z] = s.quat;
    group.current.quaternion.set(x, y, z, w); // three.js order is (x, y, z, w)
    if (toy) mood.current.rotation.x = emoteRoll();
    bodyMat.current.color.set(s.crashed ? '#4a5568' : bodyColor);
    s.motor_pct.forEach((pct, i) => {
      const m = rotorMats.current[i];
      if (m) m.emissiveIntensity = 0.05 + (pct / 100) * 1.5; // brighter rotor = harder working motor
    });
  });

  return (
    <group ref={outer}>
    {label && <Label text={label} color={body} position={[0, 0, 0.35]} size={1.2} />}
    {toy && <DizzyStars height={0.55} />}
    <group ref={group} scale={toy ? TOY_SCALE : 1}>
    <group ref={mood}>
      {toy && <ToyFace armLength={armLength} />}
      {toy && <ToyHat L={armLength} />}
      {toy && <Underglow L={armLength} />}
      <mesh>
        <boxGeometry args={[0.6 * armLength, 0.45 * armLength, 0.2 * armLength]} />
        <meshStandardMaterial ref={bodyMat} color={bodyColor} metalness={paint?.metal ?? 0} roughness={paint?.metal ? 0.3 : 1} />
      </mesh>
      {/* Nose cone points forward (+x body) so you can always see the heading. */}
      <mesh position={[0.42 * armLength, 0, 0]} rotation={[0, 0, -Math.PI / 2]}>
        <coneGeometry args={[0.1 * armLength, 0.3 * armLength, 12]} />
        <meshStandardMaterial color="#ef476f" />
      </mesh>
      {MOTORS.map((m, i) => (
        <group key={i}>
          <mesh position={[(m.x * a) / 2, (m.y * a) / 2, 0]} rotation={[0, 0, Math.atan2(m.y, m.x)]}>
            <boxGeometry args={[armLength, 0.07 * armLength, 0.06 * armLength]} />
            <meshStandardMaterial color={m.front ? '#ef476f' : '#4a5568'} />
          </mesh>
          <mesh position={[m.x * a, m.y * a, 0.1 * armLength]} rotation={[Math.PI / 2, 0, 0]}>
            <cylinderGeometry args={[rotorRadius, rotorRadius, 0.01, 28]} />
            <meshStandardMaterial
              ref={(el) => {
                rotorMats.current[i] = el;
              }}
              color={toy ? (m.y > 0 ? '#ff6b81' : '#7bed9f') : '#90e0ef'}
              emissive={toy ? (m.y > 0 ? '#ef476f' : '#06d6a0') : '#4cc9f0'}
              transparent
              opacity={0.55}
            />
          </mesh>
        </group>
      ))}
    </group>
    </group>
    </group>
  );
}

// 🎮 Play mode's drone: drawn bigger (looks only: the physics is unchanged), with a face looking forward and
// aircraft navigation lights: RED on its left side, GREEN on its right (the rule real pilots use).
const TOY_SCALE = 2.2;

function ToyFace({ armLength: L }: { armLength: number }) {
  const eye = 0.09 * L;
  return (
    <group>
      {[1, -1].map((side) => (
        <group key={side} position={[0.31 * L, side * 0.1 * L, 0.06 * L]}>
          <mesh>
            <sphereGeometry args={[eye, 16, 12]} />
            <meshStandardMaterial color="#ffffff" />
          </mesh>
          <mesh position={[0.6 * eye, 0, 0.1 * eye]}>
            <sphereGeometry args={[0.5 * eye, 12, 10]} />
            <meshStandardMaterial color="#111" />
          </mesh>
        </group>
      ))}
      {/* a yellow arrow on top, pointing forward */}
      <mesh position={[0.05 * L, 0, 0.13 * L]} rotation={[0, 0, -Math.PI / 2]}>
        <coneGeometry args={[0.12 * L, 0.3 * L, 3]} />
        <meshStandardMaterial color="#ffd166" emissive="#ffd166" emissiveIntensity={0.4} />
      </mesh>
      {/* nav lights at the arm tips: left red, right green */}
      {[[0.5, 0.5], [-0.5, 0.5], [0.5, -0.5], [-0.5, -0.5]].map(([x, y], k) => (
        <mesh key={k} position={[x * L * 1.25, y * L * 1.25, 0.02]}>
          <sphereGeometry args={[0.05 * L, 10, 8]} />
          <meshStandardMaterial color={y > 0 ? '#ef476f' : '#06d6a0'} emissive={y > 0 ? '#ef476f' : '#06d6a0'} emissiveIntensity={1.2} />
        </mesh>
      ))}
    </group>
  );
}

/** 🎮 Camera that stays with the drone and TURNS with it, keeping whatever angle you dragged it to. It starts behind
 *  the drone (its left = the screen's left, like a racing game). The mouse still works: drag to look round, scroll to
 *  zoom; when the drone turns, your view turns with it. */
function ChaseCamera({ enabled }: { enabled: boolean }) {
  const controls = useThree((s) => s.controls) as unknown as { target: THREE.Vector3; update: () => void } | null;
  const camera = useThree((s) => s.camera);
  const state = useRef<{ yaw: number | null; placed: boolean; room?: number }>({ yaw: null, placed: false });
  const pos = useMemo(() => new THREE.Vector3(), []);
  const offset = useMemo(() => new THREE.Vector3(), []);
  const up = useMemo(() => new THREE.Vector3(0, 1, 0), []);
  useFrame(() => {
    const s = sim.latest;
    if (!enabled) {
      state.current = { yaw: null, placed: false };
      return;
    }
    if (!s || !controls) return;
    const yaw = s.euler_rad[2];
    enuToThree(s.pos_m, pos);
    if (state.current.room !== showroom.version) state.current.placed = false; // 🏪 the hangar opened or closed
    if (!state.current.placed) {
      if (showroom.on) {
        // 🏪 showroom: 3 m away at its front-left, a little above, so you see its face and hat
        const a = yaw + 0.6;
        enuToThree([s.pos_m[0] + 3.0 * Math.cos(a), s.pos_m[1] + 3.0 * Math.sin(a), s.pos_m[2] + 1.1], camera.position);
      } else {
        // first frame: put the camera 4.5 m behind and 1.4 m above the drone (17° down: the horizon stays in view, like a game)
        const c = Math.cos(yaw), sn = Math.sin(yaw);
        enuToThree([s.pos_m[0] - 4.5 * c, s.pos_m[1] - 4.5 * sn, s.pos_m[2] + 1.4], camera.position);
      }
      controls.target.copy(pos);
      state.current = { yaw, placed: true, room: showroom.version };
    }
    offset.copy(camera.position).sub(controls.target);
    const dyaw = Math.atan2(Math.sin(yaw - (state.current.yaw ?? yaw)), Math.cos(yaw - (state.current.yaw ?? yaw)));
    offset.applyAxisAngle(up, dyaw); // the drone turned: turn the view by the same angle
    state.current.yaw = yaw;
    controls.target.copy(pos);
    camera.position.copy(pos).add(offset);
    controls.update();
  });
  return null;
}

/** Wingmen (multi-drone formation): up to 4 extra drones, drawn from the formation part of each state. */
function Wingmen({ armLength }: { armLength: number }) {
  return (
    <>
      {WINGMAN_COLORS.map((c, i) => (
        <Drone key={i} armLength={armLength} body={c} label={String(i + 1)} pick={() => sim.latest?.formation?.wingmen[i]} />
      ))}
    </>
  );
}

/** The real ArduPilot (SITL) drone, orange, on its own pad 4 m south of yours. */
const ARDUPILOT_COLOR = '#ff8c42';

function ArduPilotDrone({ armLength }: { armLength: number }) {
  return (
    <Drone armLength={armLength} body={ARDUPILOT_COLOR} label="ArduPilot" pick={() => {
      const a = sim.latest?.sitl;
      return a?.pos_m && a.quat ? { pos_m: a.pos_m, quat: a.quat, motor_pct: a.motor_pct ?? [0, 0, 0, 0] } : null;
    }} />
  );
}

/** Where the ArduPilot drone REALLY is (from the simulator), shown only when it differs from what its EKF
 *  believes (the orange drone): e.g. GPS spoofing. */
function ArduPilotTruth() {
  const m = useRef<THREE.Mesh>(null!);
  useFrame(() => {
    const a = sim.latest?.sitl;
    const t = a?.truth_m, p = a?.pos_m;
    const show = !!t && !!p && a?.state !== 'off' && Math.hypot(t[0] - p[0], t[1] - p[1]) > 0.5;
    m.current.visible = show;
    if (show) m.current.position.set(t![0], t![1], t![2]);
  });
  return (
    <mesh ref={m}>
      <sphereGeometry args={[0.35, 16, 12]} />
      <meshBasicMaterial color="#ffffff" wireframe />
    </mesh>
  );
}

function ArduPilotPad() {
  const pad = useRef<THREE.Mesh>(null!);
  useFrame(() => {
    const a = sim.latest?.sitl;
    pad.current.visible = !!a && a.state !== 'off';
    if (a) pad.current.position.set(a.pad_m[0], a.pad_m[1], 0.005);
  });
  return (
    <mesh ref={pad}>
      <circleGeometry args={[0.6, 32]} />
      <meshBasicMaterial color={ARDUPILOT_COLOR} transparent opacity={0.35} />
    </mesh>
  );
}

const pickOwnTrail = () => (sim.latest ? { t_s: sim.latest.t_s, pos_m: sim.latest.pos_m } : null);
const pickArduPilotTrail = () => {
  const a = sim.latest?.sitl;
  return a?.pos_m && a.t_s !== undefined && a.state !== 'off' ? { t_s: a.t_s, pos_m: a.pos_m } : null;
};

/** 📡 Lidar: the beams of the latest scan (red = hit something) and the map of everything it has hit. */
function LidarView() {
  const { rays, cubes, mapRef, keyRef } = useMemo(() => {
    const geom = new THREE.BufferGeometry();
    geom.setAttribute('position', new THREE.BufferAttribute(new Float32Array(72 * 2 * 3), 3));
    geom.setAttribute('color', new THREE.BufferAttribute(new Float32Array(72 * 2 * 3), 3));
    const rays = new THREE.LineSegments(geom, new THREE.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.7 }));
    rays.frustumCulled = false;
    const cubes = new THREE.InstancedMesh(new THREE.BoxGeometry(0.18, 0.18, 0.18), new THREE.MeshBasicMaterial({ color: '#ef476f' }), 4000);
    cubes.count = 0;
    cubes.frustumCulled = false;
    return { rays, cubes, mapRef: { current: [] as [number, number][] }, keyRef: { current: '' } };
  }, []);
  const m4 = useMemo(() => new THREE.Matrix4(), []);
  useFrame(() => {
    const l = sim.latest?.lidar;
    rays.visible = !!l;
    cubes.visible = !!l;
    if (!l) {
      mapRef.current = [];
      return;
    }
    const pos = rays.geometry.attributes.position as THREE.BufferAttribute;
    const col = rays.geometry.attributes.color as THREE.BufferAttribute;
    const n = l.ranges.length;
    const [ox, oy, oz] = l.origin;
    for (let i = 0; i < n; i++) {
      const a = (i / n) * Math.PI * 2;
      const r = l.ranges[i];
      const hit = r < l.range_m - 1e-3;
      pos.setXYZ(2 * i, ox, oy, oz);
      pos.setXYZ(2 * i + 1, ox + r * Math.cos(a), oy + r * Math.sin(a), oz);
      const c = hit ? [1, 0.28, 0.43] : [0.3, 0.79, 0.94];
      const f = hit ? 1 : 0.25; // misses fade out
      col.setXYZ(2 * i, c[0] * f, c[1] * f, c[2] * f);
      col.setXYZ(2 * i + 1, c[0] * f, c[1] * f, c[2] * f);
    }
    pos.needsUpdate = true;
    col.needsUpdate = true;
    if (l.map) mapRef.current = l.map; // the server only sends the map when it changed
    const key = `${l.map_version}:${mapRef.current.length}:${oz.toFixed(1)}`;
    if (key !== keyRef.current) {
      keyRef.current = key;
      const cells = mapRef.current.slice(0, 4000);
      cells.forEach(([x, y], i) => cubes.setMatrixAt(i, m4.makeTranslation(x, y, Math.max(0.09, oz))));
      cubes.count = cells.length;
      cubes.instanceMatrix.needsUpdate = true;
    }
  });
  return (
    <>
      <primitive object={rays} />
      <primitive object={cubes} />
    </>
  );
}

/** The path flown so far: a line that grows as the drone moves (last ~1500 points). */
function Trail({ pick = pickOwnTrail, color = '#4cc9f0' }: { pick?: () => { t_s: number; pos_m: Vec3 } | null; color?: string }) {
  const N = 1500;
  const { line, positions } = useMemo(() => {
    const positions = new Float32Array(N * 3);
    const geom = new THREE.BufferGeometry();
    geom.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    geom.setDrawRange(0, 0);
    const line = new THREE.Line(geom, new THREE.LineBasicMaterial({ color }));
    line.frustumCulled = false;
    return { line, positions };
  }, [color]);
  const count = useRef(0);
  const lastT = useRef(-1);

  useFrame(() => {
    const s = pick();
    if (!s || s.t_s === lastT.current) return;
    if (s.t_s < lastT.current) count.current = 0; // sim was reset: clear the trail
    lastT.current = s.t_s;
    const n = count.current;
    if (n > 0) {
      const i = (n - 1) * 3;
      const d = Math.hypot(positions[i] - s.pos_m[0], positions[i + 1] - s.pos_m[1], positions[i + 2] - s.pos_m[2]);
      if (d < 0.03) return;
    }
    if (n === N) {
      positions.copyWithin(0, 3);
      count.current = N - 1;
    }
    positions.set(s.pos_m, count.current * 3);
    count.current++;
    const geom = line.geometry;
    geom.attributes.position.needsUpdate = true;
    geom.setDrawRange(0, count.current);
  });

  return <primitive object={line} />;
}

/** Where the drone is trying to go (shown while armed) and its shadow on the ground. */
function Markers({ armLength }: { armLength: number }) {
  const target = useRef<THREE.Group>(null!);
  const shadow = useRef<THREE.Mesh>(null!);
  useFrame(() => {
    const s = sim.latest;
    if (!s) return;
    target.current.visible = s.armed;
    target.current.position.set(s.setpoint.x_m, s.setpoint.y_m, Math.max(0, s.setpoint.alt_m));
    shadow.current.position.set(s.pos_m[0], s.pos_m[1], 0.002);
    const mat = shadow.current.material as THREE.MeshBasicMaterial;
    mat.opacity = Math.max(0.08, 0.45 - s.pos_m[2] * 0.03);
  });
  return (
    <>
      <group ref={target}>
        <mesh>
          <sphereGeometry args={[0.05, 16, 12]} />
          <meshBasicMaterial color="#ffd166" transparent opacity={0.8} />
        </mesh>
        <mesh>
          <torusGeometry args={[0.15, 0.008, 8, 32]} />
          <meshBasicMaterial color="#ffd166" />
        </mesh>
      </group>
      <mesh ref={shadow}>
        <circleGeometry args={[armLength * 1.1, 32]} />
        <meshBasicMaterial color="#000000" transparent opacity={0.4} depthWrite={false} />
      </mesh>
    </>
  );
}

function Axes() {
  return (
    <>
      <axesHelper args={[1]} />
      <Label text="E (x)" color="#ff6b6b" position={[1.25, 0, 0]} />
      <Label text="N (y)" color="#51cf66" position={[0, 1.25, 0]} />
      <Label text="Up (z)" color="#4dabf7" position={[0, 0, 1.2]} />
    </>
  );
}

/** Keep the camera's orbit centred on the drone (moves camera and target together). */
function FollowCamera({ enabled }: { enabled: boolean }) {
  const controls = useThree((s) => s.controls) as unknown as { target: THREE.Vector3 } | null;
  const camera = useThree((s) => s.camera);
  const tmp = useMemo(() => new THREE.Vector3(), []);
  useFrame(() => {
    const s = sim.latest;
    if (!enabled || !controls || !s) return;
    enuToThree(s.pos_m, tmp);
    camera.position.add(tmp.clone().sub(controls.target));
    controls.target.copy(tmp);
  });
  return null;
}

/** A see-through outline at the ESTIMATED position and tilt (only while sensor noise is on).
 *  The gap between it and the real drone is the estimation error. */
function GhostDrone({ armLength }: { armLength: number }) {
  const group = useRef<THREE.Group>(null!);
  const a = armLength / Math.SQRT2;
  useFrame(() => {
    const s = sim.latest;
    group.current.visible = !!s?.est_pos_m;
    if (!s?.est_pos_m || !s.est_quat) return;
    group.current.position.set(...s.est_pos_m);
    const [w, x, y, z] = s.est_quat;
    group.current.quaternion.set(x, y, z, w);
  });
  return (
    <group ref={group} visible={false}>
      {MOTORS.map((m, i) => (
        <mesh key={i} position={[m.x * a, m.y * a, 0.1 * armLength]}>{/* a torus already lies flat (in x-y) */}
          <torusGeometry args={[0.45 * armLength, 0.006, 6, 28]} />
          <meshBasicMaterial color="#ff6bd6" transparent opacity={0.8} />
        </mesh>
      ))}
      <mesh rotation={[0, 0, Math.PI / 4]}>
        <boxGeometry args={[2 * armLength, 0.012, 0.012]} />
        <meshBasicMaterial color="#ff6bd6" transparent opacity={0.8} />
      </mesh>
      <mesh rotation={[0, 0, -Math.PI / 4]}>
        <boxGeometry args={[2 * armLength, 0.012, 0.012]} />
        <meshBasicMaterial color="#ff6bd6" transparent opacity={0.8} />
      </mesh>
    </group>
  );
}

/** An arrow above the drone showing the wind right now: points where the air is going, longer = stronger. */
function WindArrow() {
  const arrow = useMemo(() => new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 1, '#e0f7ff', 0.18, 0.1), []);
  const dir = useMemo(() => new THREE.Vector3(), []);
  useEffect(() => () => arrow.dispose(), [arrow]);
  useFrame(() => {
    const s = sim.latest;
    const w = s?.wind_m_s;
    const speed = w ? Math.hypot(w[0], w[1], w[2]) : 0;
    arrow.visible = !!s && speed > 0.05;
    if (!s || !w || !arrow.visible) return;
    arrow.position.set(s.pos_m[0], s.pos_m[1], s.pos_m[2] + 0.5);
    arrow.setDirection(dir.set(w[0], w[1], w[2]).normalize());
    arrow.setLength(0.25 + 0.12 * speed, 0.18, 0.1); // 6 m/s is about 1 m long
  });
  return <primitive object={arrow} />;
}

/** The loaded mission course (if any), and a camera move to show all of it whenever a different course loads. */
function CourseLayer() {
  const { course, race } = useSimUi();
  return (
    <>
      {course && <CourseView course={course} />}
      {course?.site && <FarmView site={course.site} perM={course.footprint_per_m ?? [1.4, 1.05]} />}
      {race && <RaceView race={race} />}
    </>
  );
}

function FrameCourse() {
  const { course, race } = useSimUi();
  const controls = useThree((s) => s.controls) as unknown as { target: THREE.Vector3; update: () => void } | null;
  const camera = useThree((s) => s.camera);
  const invalidate = useThree((s) => s.invalidate);
  const id = course ? `course:${course.id}` : race ? `race:${race.id}` : null;
  const last = useRef<string | null>(null);
  useEffect(() => {
    if (!controls || id === last.current) return;
    last.current = id;
    if (course || race) {
      const { cx, cy, span } = course ? (course.site ? siteBounds(course.site) : courseBounds(course)) : raceBounds(race!);
      controls.target.set(cx, 1, -cy); // three.js coords: (east, up, -north)
      camera.position.set(cx, 1 + span * 0.75, -cy + span * 0.95); // from the south, looking north
    } else {
      controls.target.set(0, 0.5, 0);
      camera.position.set(2.5, 2.2, 3.5);
    }
    controls.update();
    invalidate();
  }, [id, course, race, controls, camera, invalidate]);
  return null;
}

/** 📍 An invisible floor that turns a short click (not a drag: dragging turns the view) into a spot on the ground. */
function GroundClick({ onClick }: { onClick: (x: number, y: number) => void }) {
  const down = useRef<{ x: number; y: number } | null>(null);
  const ref = useRef<THREE.Mesh>(null!);
  useFrame(() => {
    const p = sim.latest?.pos_m ?? [0, 0, 0];
    ref.current.position.set(p[0], p[1], 0.005); // centred on the drone: you can click anywhere you can see
  });
  return (
    <mesh
      ref={ref}
      position={[0, 0, 0.005]}
      onPointerDown={(e) => { down.current = { x: e.nativeEvent.clientX, y: e.nativeEvent.clientY }; }}
      onPointerUp={(e) => {
        const d = down.current;
        down.current = null;
        if (!d || Math.hypot(e.nativeEvent.clientX - d.x, e.nativeEvent.clientY - d.y) > 6 || e.nativeEvent.button !== 0) return;
        e.stopPropagation();
        onClick(e.point.x, -e.point.z); // three.js (x, y up, z) -> ENU (x east, y north)
      }}
    >
      <planeGeometry args={[400, 400]} />
      <meshBasicMaterial transparent opacity={0} depthWrite={false} />
    </mesh>
  );
}

export default function Scene({ armLength, follow, chase = false, toy = false, onGroundClick }: { armLength: number; follow: boolean; chase?: boolean; toy?: boolean; onGroundClick?: (x: number, y: number) => void }) {
  const { scenery, terrain } = useSimUi();
  const real = scenery === 'real';
  return (
    <>
    <Canvas frameloop="demand" dpr={[1, 1.5]} shadows={real} camera={{ position: [2.5, 2.2, 3.5], fov: 50, near: 0.05, far: 2500 }}
      gl={{ preserveDrawingBuffer: true }} /* the 🎬 recorder copies the picture at its own pace */
      onCreated={({ gl }) => { sceneCanvas.current = gl.domElement; }}>
      {!real && <color attach="background" args={['#0f1420']} />}
      <ambientLight intensity={real ? 0.35 : 0.7} />
      {!real && <directionalLight position={[5, 10, 4]} intensity={1.2} />}
      <World />
      <Rain />
      {!real && !terrain && (
        <Grid
          args={[60, 60]}
          cellSize={0.5}
          cellThickness={0.6}
          cellColor="#2c3648"
          sectionSize={5}
          sectionThickness={1.2}
          sectionColor="#4a5a78"
          fadeDistance={60}
          infiniteGrid
        />
      )}
      <group rotation={ENU_TO_THREE}>
        {!toy && <Axes />}
        {toy && <FxLayer />}{toy && <LookTrail />}{toy && <FixTarget />}{/* ✨ sparkles, bursts, confetti (🎮 Play only) */}{/* x/y/z arrows are for 🔧 Engineer; 🎮 Play has the compass and the nav lights */}
        <CourseLayer />
        <WindArrow />
        <GhostDrone armLength={armLength} />
        <Trail />
        <Markers armLength={armLength} />
        <Drone armLength={armLength} pick={() => sim.latest} toy={toy} />
        <Wingmen armLength={armLength} />
        <ArduPilotPad />
        <Trail pick={pickArduPilotTrail} color={ARDUPILOT_COLOR} />
        <ArduPilotDrone armLength={armLength} />
        <ArduPilotTruth />
        <LidarView />
        <ExploreView />
        <LoopView />
        <ShowView />
        <DroneLight />
        {onGroundClick && <GroundClick onClick={onGroundClick} />}
      </group>
      <OrbitControls makeDefault target={[0, 0.5, 0]} maxPolarAngle={Math.PI / 2 - 0.02} />
      <FollowCamera enabled={follow && !chase} />
      <ChaseCamera enabled={chase} />
      <FrameCourse />
      <RedrawOnState />
    </Canvas>
    <div className="scene-corner">
      <RecordButton />
      <button className="scenery-toggle" onClick={() => sim.setScenery(real ? 'simple' : 'real')}
        title="Realistic: grass, sky, trees and the sun's shadow. Simple: the plain grid (lighter on the graphics card, easier to judge distances).">
        {real ? '🌳 Realistic' : '▦ Simple'}
      </button>
      {terrain?.attribution && <span className="scene-attrib">{terrain.attribution}</span>}
    </div>
    </>
  );
}
