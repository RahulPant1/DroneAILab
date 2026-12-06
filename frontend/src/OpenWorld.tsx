// 🌍 The open world in 3D: the chunks around the drone (ground, trees, houses) plus the landmarks.
// The backend generates the world from a seed (backend/autonomy/openworld.py), the same every time. We ask for the
// square of chunks around the drone whenever it has moved a chunk away from the last centre, and draw:
//   - the ground as ONE texture for the whole square (each 2 m surface cell blended with its neighbours), with a
//     fine detail texture multiplied on top so it doesn't look blurry up close;
//   - trees and houses as instanced meshes (thousands of them, a handful of draw calls);
//   - the landmarks as small models with labels you can see from anywhere (a navigation aid, like in games).
// Everything here is drawn inside World's ENU group: x east, y north, z up.

import { useFrame } from '@react-three/fiber';
import { useEffect, useMemo, useRef, useState } from 'react';
import * as THREE from 'three';
import { sim, useSimUi, type Landmark, type OpenWorldInfo, type OwChunk } from './sim';
import AvoidLayer from './Avoid';
import ChaseLayer from './ChaseView';
import TrailView from './TrailView';

/** 🎯 The quest's current target (set by NavHud), for the beam. */
export const navTarget: { current: { x: number; y: number } | null } = { current: null };

export const LOAD_RADIUS = 5; // chunks each way: an 11 × 11 square (704 m across for 64 m chunks)
const PX_PER_CELL = 3; // ground texture pixels per 2 m surface cell (0.67 m per pixel)

// Surface colours (same order as backend SURFACE_NAMES): grass, forest floor, wheat, ploughed, greens, road, water, sand
export const SURFACE_RGB: [number, number, number][] = [
  [92, 128, 58], [52, 84, 40], [214, 186, 92], [124, 92, 62], [112, 164, 74], [96, 96, 100], [58, 104, 150], [214, 198, 148],
];

export interface OwArea {
  version: number;
  cx: number; // centre chunk
  cy: number;
  n: number; // cells per side of the whole square
  x0: number; // world position of the square's south-west corner
  y0: number;
  cellM: number;
  codes: Uint8Array; // n × n, row 0 = south
  trees: number[][];
  houses: number[][];
  coins: [string, number, number, number, number][]; // id, x, y, z, value (1 = 🪙, 10 = ⭐)
}

/** The loaded square of chunks, shared with the minimap (a tiny store: no React context needed). */
export const owArea: { current: OwArea | null; listeners: Set<() => void> } = { current: null, listeners: new Set() };

function decode(b64: string): Uint8Array {
  const bin = atob(b64);
  const out = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
  return out;
}

function assemble(info: OpenWorldInfo, chunks: OwChunk[], cx: number, cy: number, version: number): OwArea {
  const per = info.cells, side = 2 * LOAD_RADIUS + 1, n = side * per;
  const codes = new Uint8Array(n * n);
  const trees: number[][] = [], houses: number[][] = [];
  const coins: OwArea['coins'] = [];
  for (const c of chunks) {
    const ox = (c.cx - cx + LOAD_RADIUS) * per, oy = (c.cy - cy + LOAD_RADIUS) * per;
    const s = decode(c.surface);
    for (let r = 0; r < per; r++) codes.set(s.subarray(r * per, (r + 1) * per), (oy + r) * n + ox);
    trees.push(...c.trees);
    houses.push(...c.houses);
    coins.push(...(c.coins ?? []));
  }
  return { version, cx, cy, n, x0: (cx - LOAD_RADIUS) * info.chunk_m, y0: (cy - LOAD_RADIUS) * info.chunk_m, cellM: info.cell_m, codes, trees, houses, coins };
}

/** A small repeatable hash in [0, 1) for integer pixel coordinates (world-locked texture noise). */
function hash(x: number, y: number): number {
  let h = (Math.imul(x, 374761393) + Math.imul(y, 668265263)) | 0;
  h = Math.imul(h ^ (h >>> 13), 1274126177);
  return ((h ^ (h >>> 16)) >>> 0) / 4294967296;
}

/** The ground picture for the whole square: blended cell colours, field rows, a little noise. North = top. */
function groundTexture(a: OwArea, cellM: number): THREE.CanvasTexture {
  const W = a.n * PX_PER_CELL;
  const c = document.createElement('canvas');
  c.width = c.height = W;
  const g = c.getContext('2d')!;
  const img = g.createImageData(W, W);
  const pxM = cellM / PX_PER_CELL;
  const gx0 = Math.round(a.x0 / pxM), gy0 = Math.round(a.y0 / pxM); // world pixel index of the corner (for the noise)
  const code = (i: number, j: number) => a.codes[Math.min(a.n - 1, Math.max(0, j)) * a.n + Math.min(a.n - 1, Math.max(0, i))];
  for (let py = 0; py < W; py++) {
    const fy = (W - 1 - py + 0.5) / PX_PER_CELL - 0.5; // cell units, from the south
    const j = Math.floor(fy), ty = fy - j;
    for (let px = 0; px < W; px++) {
      const fx = (px + 0.5) / PX_PER_CELL - 0.5;
      const i = Math.floor(fx), tx = fx - i;
      const ws = [(1 - tx) * (1 - ty), tx * (1 - ty), (1 - tx) * ty, tx * ty];
      const cs = [code(i, j), code(i + 1, j), code(i, j + 1), code(i + 1, j + 1)];
      let r = 0, gg = 0, b = 0;
      const wx = gx0 + px, wy = gy0 + (W - 1 - py);
      for (let k = 0; k < 4; k++) {
        const col = SURFACE_RGB[cs[k]];
        let f = 1;
        if (cs[k] >= 2 && cs[k] <= 4) f = 0.86 + 0.14 * Math.sin((wx * pxM * 2 * Math.PI) / 2.4); // crop rows (north-south)
        if (cs[k] === 6) f = 0.93 + 0.07 * Math.sin((wx + wy) * 0.35);
        r += ws[k] * col[0] * f;
        gg += ws[k] * col[1] * f;
        b += ws[k] * col[2] * f;
      }
      const n = 0.88 + 0.24 * hash(wx >> 1, wy >> 1);
      const o = 4 * (py * W + px);
      img.data[o] = r * n;
      img.data[o + 1] = gg * n;
      img.data[o + 2] = b * n;
      img.data[o + 3] = 255;
    }
  }
  g.putImageData(img, 0, 0);
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = 8;
  return t;
}

/** Fine grey detail (mean ~1 after the shader's ×2), tiled every 4 m, multiplied onto the ground. */
function detailTexture(): THREE.CanvasTexture {
  const n = 128;
  const c = document.createElement('canvas');
  c.width = c.height = n;
  const g = c.getContext('2d')!;
  const img = g.createImageData(n, n);
  for (let y = 0; y < n; y++) for (let x = 0; x < n; x++) {
    const v = 128 + 40 * (hash(x, y) - 0.5) + 30 * (hash(x >> 2, y >> 2) - 0.5) + 20 * (hash(x >> 4, y >> 4) - 0.5);
    const o = 4 * (y * n + x);
    img.data[o] = img.data[o + 1] = img.data[o + 2] = v;
    img.data[o + 3] = 255;
  }
  g.putImageData(img, 0, 0);
  const t = new THREE.CanvasTexture(c);
  t.wrapS = t.wrapT = THREE.RepeatWrapping;
  return t;
}

function Ground({ a, cellM }: { a: OwArea; cellM: number }) {
  const tex = useMemo(() => groundTexture(a, cellM), [a, cellM]);
  useEffect(() => () => tex.dispose(), [tex]);
  const detail = useMemo(detailTexture, []);
  useEffect(() => () => detail.dispose(), [detail]);
  const size = a.n * cellM;
  const mat = useMemo(() => {
    const m = new THREE.MeshStandardMaterial({ map: tex, roughness: 1 });
    m.onBeforeCompile = (shader) => {
      shader.uniforms.detail = { value: detail };
      shader.uniforms.detailRepeat = { value: size / 4 };
      shader.fragmentShader = shader.fragmentShader
        .replace('#include <common>', '#include <common>\nuniform sampler2D detail;\nuniform float detailRepeat;')
        .replace('#include <map_fragment>', '#include <map_fragment>\ndiffuseColor.rgb *= texture2D(detail, vMapUv * detailRepeat).rgb * 2.0;');
    };
    return m;
  }, [tex, detail, size]);
  useEffect(() => () => mat.dispose(), [mat]);
  return (
    <mesh position={[a.x0 + size / 2, a.y0 + size / 2, 0]} material={mat} receiveShadow userData={{ noShadow: true }}>
      <planeGeometry args={[size, size]} />
    </mesh>
  );
}

const UP = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), Math.PI / 2); // three's y axis -> ENU z

function Trees({ trees }: { trees: number[][] }) {
  const trunks = useRef<THREE.InstancedMesh>(null!);
  const firs = useRef<THREE.InstancedMesh>(null!);
  const oaks = useRef<THREE.InstancedMesh>(null!);
  const nFir = trees.filter((t) => t[4] < 0.45).length;
  const nOak = trees.length - nFir;
  useEffect(() => {
    const m = new THREE.Matrix4(), col = new THREE.Color(), p = new THREE.Vector3(), s = new THREE.Vector3();
    let f = 0, o = 0;
    trees.forEach(([x, y, h, r, shade], i) => {
      m.compose(p.set(x, y, 0.2 * h), UP, s.set(1, 0.4 * h, 1));
      trunks.current.setMatrixAt(i, m);
      if (shade < 0.45) {
        m.compose(p.set(x, y, 0.62 * h), UP, s.set(r, 0.76 * h, r));
        firs.current.setMatrixAt(f, m);
        firs.current.setColorAt(f++, col.setHSL(0.3 + 0.05 * shade, 0.4, 0.16 + 0.1 * shade));
      } else {
        m.compose(p.set(x, y, 0.62 * h), UP, s.set(r * 1.15, 0.33 * h, r * 1.15));
        oaks.current.setMatrixAt(o, m);
        oaks.current.setColorAt(o++, col.setHSL(0.22 + 0.08 * shade, 0.45, 0.22 + 0.1 * shade));
      }
    });
    for (const mesh of [trunks.current, firs.current, oaks.current]) {
      mesh.instanceMatrix.needsUpdate = true;
      if (mesh.instanceColor) mesh.instanceColor.needsUpdate = true;
      mesh.computeBoundingSphere();
    }
  }, [trees]);
  return (
    <group userData={{ noShadow: true }}>
      <instancedMesh ref={trunks} args={[undefined, undefined, trees.length]} userData={{ noShadow: true }}>
        <cylinderGeometry args={[0.15, 0.25, 1, 6]} />
        <meshStandardMaterial color="#5a4330" roughness={1} />
      </instancedMesh>
      <instancedMesh ref={firs} args={[undefined, undefined, nFir]} userData={{ noShadow: true }}>
        <coneGeometry args={[1, 1, 7]} />
        <meshStandardMaterial roughness={0.95} />
      </instancedMesh>
      <instancedMesh ref={oaks} args={[undefined, undefined, nOak]} userData={{ noShadow: true }}>
        <icosahedronGeometry args={[1, 1]} />
        <meshStandardMaterial roughness={0.95} flatShading />
      </instancedMesh>
    </group>
  );
}

/** A roof: a triangular prism 1 long (x, the ridge), 1 wide (y), 1 high (z), standing on z = 0. */
function roofGeometry(): THREE.BufferGeometry {
  const v = (x: number, y: number, z: number) => [x, y, z];
  const A = v(-0.5, -0.5, 0), B = v(0.5, -0.5, 0), C = v(0.5, 0.5, 0), D = v(-0.5, 0.5, 0), E = v(-0.5, 0, 1), F = v(0.5, 0, 1);
  const tris = [A, B, F, A, F, E, C, D, E, C, E, F, A, E, D, B, C, F, A, D, C, A, C, B].flat();
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(tris, 3));
  g.computeVertexNormals();
  return g;
}

const WALLS = ['#efe6d2', '#f4f1ea', '#eadcb0', '#e8cfc4', '#d9d6cf'];
const ROOFS = ['#a44a32', '#5b5a5e', '#7a4b33'];

function Houses({ houses }: { houses: number[][] }) {
  const walls = useRef<THREE.InstancedMesh>(null!);
  const roofs = useRef<THREE.InstancedMesh>(null!);
  const roof = useMemo(roofGeometry, []);
  useEffect(() => () => roof.dispose(), [roof]);
  useEffect(() => {
    const m = new THREE.Matrix4(), col = new THREE.Color(), p = new THREE.Vector3(), s = new THREE.Vector3(), q = new THREE.Quaternion();
    const turn = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI / 2);
    houses.forEach(([x, y, w, d, wall, rh, c, ew], i) => {
      m.compose(p.set(x, y, wall / 2), q.identity(), s.set(w, d, wall));
      walls.current.setMatrixAt(i, m);
      walls.current.setColorAt(i, col.set(WALLS[Math.floor(c * WALLS.length) % WALLS.length]));
      if (ew) m.compose(p.set(x, y, wall), q.identity(), s.set(w + 0.6, d + 0.6, rh));
      else m.compose(p.set(x, y, wall), turn, s.set(d + 0.6, w + 0.6, rh)); // ridge north-south
      roofs.current.setMatrixAt(i, m);
      roofs.current.setColorAt(i, col.set(ROOFS[Math.floor(c * 7) % ROOFS.length]));
    });
    for (const mesh of [walls.current, roofs.current]) {
      mesh.instanceMatrix.needsUpdate = true;
      if (mesh.instanceColor) mesh.instanceColor.needsUpdate = true;
      mesh.computeBoundingSphere();
    }
  }, [houses]);
  return (
    <group>
      <instancedMesh ref={walls} args={[undefined, undefined, houses.length]}>
        <boxGeometry args={[1, 1, 1]} />
        <meshStandardMaterial roughness={0.9} />
      </instancedMesh>
      <instancedMesh ref={roofs} args={[roof, undefined, houses.length]}>
        <meshStandardMaterial roughness={0.8} flatShading />
      </instancedMesh>
    </group>
  );
}

// ---- landmarks ----

/** A cylinder standing on z = z0 (three's cylinders stand along y; turn them to ENU z). */
function Pillar({ x, y, z0, h, r0, r1 = r0, color, seg = 16, emissive }: { x: number; y: number; z0: number; h: number; r0: number; r1?: number; color: string; seg?: number; emissive?: string }) {
  return (
    <mesh position={[x, y, z0 + h / 2]} rotation={[Math.PI / 2, 0, 0]}>
      <cylinderGeometry args={[r1, r0, h, seg]} />
      <meshStandardMaterial color={color} roughness={0.8} emissive={emissive ?? '#000000'} emissiveIntensity={emissive ? 1.5 : 0} />
    </mesh>
  );
}

function Spinner({ position, axis, speed, children }: { position: [number, number, number]; axis: 'x' | 'y' | 'z'; speed: number; children: React.ReactNode }) {
  const g = useRef<THREE.Group>(null!);
  useFrame(() => {
    const t = (sim.latest?.t_s ?? 0) * speed; // turns with sim time (so a paused sim stands still)
    if (axis === 'x') g.current.rotation.x = t;
    else if (axis === 'y') g.current.rotation.y = t;
    else g.current.rotation.z = t;
  });
  return <group ref={g} position={position}>{children}</group>;
}

function Windmill({ x_m: x, y_m: y }: Landmark) {
  return (
    <group>
      <Pillar x={x} y={y} z0={0} h={13} r0={2.6} r1={1.7} color="#e9e2d0" />
      <mesh position={[x, y, 14.5]} rotation={[Math.PI / 2, 0, 0]}>
        <coneGeometry args={[2.2, 3.5, 12]} />
        <meshStandardMaterial color="#7a3b2e" roughness={0.8} />
      </mesh>
      {/* the sails face south (toward home) and turn around a north-south axis */}
      <Spinner position={[x, y - 2.4, 12.5]} axis="y" speed={0.8}>
        {[0, 1, 2, 3].map((k) => (
          <mesh key={k} rotation={[0, (k * Math.PI) / 2, 0]} position={[0, 0, 0]}>
            <boxGeometry args={[0.15, 0.2, 14]} />
            <meshStandardMaterial color="#5a4330" />
            <mesh position={[0.7, 0, 3.8]}>
              <boxGeometry args={[1.3, 0.05, 6]} />
              <meshStandardMaterial color="#f4efe4" side={THREE.DoubleSide} />
            </mesh>
          </mesh>
        ))}
      </Spinner>
    </group>
  );
}

function WaterTower({ x_m: x, y_m: y }: Landmark) {
  return (
    <group>
      {[[-2, -2], [2, -2], [2, 2], [-2, 2]].map(([dx, dy], k) => (
        <Pillar key={k} x={x + dx} y={y + dy} z0={0} h={16.5} r0={0.25} color="#8d99ae" seg={6} />
      ))}
      <Pillar x={x} y={y} z0={16} h={6} r0={3.2} color="#9fb7c9" />
      <mesh position={[x, y, 23]} rotation={[Math.PI / 2, 0, 0]}>
        <coneGeometry args={[3.4, 2, 16]} />
        <meshStandardMaterial color="#6c7a89" roughness={0.6} />
      </mesh>
    </group>
  );
}

function Mast({ x_m: x, y_m: y, height_m }: Landmark) {
  const seg = height_m / 6;
  const blink = useRef<THREE.MeshStandardMaterial>(null!);
  useFrame(() => {
    blink.current.emissiveIntensity = Math.floor((sim.latest?.t_s ?? 0) * 1.2) % 2 ? 0.2 : 3;
  });
  return (
    <group>
      {[0, 1, 2, 3, 4, 5].map((k) => (
        <mesh key={k} position={[x, y, seg * (k + 0.5)]}>
          <boxGeometry args={[1.2 - k * 0.12, 1.2 - k * 0.12, seg]} />
          <meshStandardMaterial color={k % 2 ? '#f4f4f4' : '#d62828'} roughness={0.7} />
        </mesh>
      ))}
      <mesh position={[x, y, height_m + 0.5]}>
        <sphereGeometry args={[0.6, 12, 8]} />
        <meshStandardMaterial ref={blink} color="#ff2d2d" emissive="#ff2d2d" />
      </mesh>
    </group>
  );
}

function Lighthouse({ x_m: x, y_m: y }: Landmark) {
  const { weather, showOn } = useSimUi();
  const dark = showOn || weather.light !== 'day' || !!weather.fog_m;
  return (
    <group>
      {dark && ( // 🌦 at dusk, at night and in fog the lighthouse's beam sweeps round
        <Spinner position={[x, y, 18.2]} axis="z" speed={1.2}>
          <mesh position={[30, 0, 0]} rotation={[0, 0, Math.PI / 2]}>
            <coneGeometry args={[6, 60, 24, 1, true]} />
            <meshBasicMaterial color="#fff2b0" transparent opacity={0.16} depthWrite={false} blending={THREE.AdditiveBlending} side={THREE.DoubleSide} fog={false} />
          </mesh>
        </Spinner>
      )}
      {[0, 1, 2, 3].map((k) => (
        <Pillar key={k} x={x} y={y} z0={k * 4.25} h={4.25} r0={1.9 - k * 0.2} r1={1.7 - k * 0.2} color={k % 2 ? '#f6f6f6' : '#c1121f'} />
      ))}
      <Pillar x={x} y={y} z0={17} h={2.5} r0={1.2} color="#ffd166" emissive="#ffd166" />
      <mesh position={[x, y, 20.2]} rotation={[Math.PI / 2, 0, 0]}>
        <coneGeometry args={[1.5, 1.8, 16]} />
        <meshStandardMaterial color="#1d3557" />
      </mesh>
    </group>
  );
}

function Castle({ x_m: x, y_m: y }: Landmark) {
  const stone = '#9a958b';
  const walls: [number, number, number, number][] = [[x, y - 14, 32, 4], [x, y + 14, 32, 4], [x - 14, y, 4, 24], [x + 14, y, 4, 24]];
  return (
    <group>
      {walls.map(([cx, cy, w, d], k) => (
        <mesh key={k} position={[cx, cy, 4]}>
          <boxGeometry args={[w, d, 8]} />
          <meshStandardMaterial color={stone} roughness={1} />
        </mesh>
      ))}
      {[[-14, -14], [14, -14], [-14, 14], [14, 14]].map(([dx, dy], k) => (
        <group key={k}>
          <Pillar x={x + dx} y={y + dy} z0={0} h={11} r0={3} color={stone} />
          <mesh position={[x + dx, y + dy, 12]} rotation={[Math.PI / 2, 0, 0]}>
            <coneGeometry args={[3.4, 3, 12]} />
            <meshStandardMaterial color="#3d5a80" />
          </mesh>
        </group>
      ))}
      <mesh position={[x, y, 7]}>
        <boxGeometry args={[10, 10, 14]} />
        <meshStandardMaterial color="#8a857b" roughness={1} />
      </mesh>
      <mesh position={[x, y, 15]}>
        <boxGeometry args={[0.15, 0.15, 3]} />
        <meshStandardMaterial color="#333" />
      </mesh>
      <mesh position={[x + 0.9, y, 16]}>
        <boxGeometry args={[1.6, 0.05, 1]} />
        <meshStandardMaterial color="#ef476f" side={THREE.DoubleSide} />
      </mesh>
    </group>
  );
}

function BigWheel({ x_m: x, y_m: y }: Landmark) {
  const hub = 13.5;
  return (
    <group>
      {[-1, 1].map((s) => (
        <group key={s}>
          {[-1, 1].map((t) => (
            <mesh key={t} position={[x + s * 1.0, y + t * 3.5, hub / 2]} rotation={[t * -0.25, 0, 0]}>
              <boxGeometry args={[0.4, 0.4, hub + 0.5]} />
              <meshStandardMaterial color="#adb5bd" />
            </mesh>
          ))}
        </group>
      ))}
      <Spinner position={[x, y, hub]} axis="x" speed={0.15}>
        <mesh rotation={[0, Math.PI / 2, 0]}>
          <torusGeometry args={[12, 0.3, 8, 48]} />
          <meshStandardMaterial color="#ef476f" />
        </mesh>
        {Array.from({ length: 10 }, (_, k) => {
          const a = (k / 10) * Math.PI * 2;
          return (
            <group key={k}>
              <mesh position={[0, 6 * Math.cos(a), 6 * Math.sin(a)]} rotation={[a, 0, 0]}>
                <boxGeometry args={[0.15, 12, 0.15]} />
                <meshStandardMaterial color="#f8f9fa" />
              </mesh>
              <mesh position={[0, 12 * Math.cos(a), 12 * Math.sin(a) - 1]}>
                <boxGeometry args={[1.6, 1.4, 1.4]} />
                <meshStandardMaterial color={['#ffd166', '#06d6a0', '#118ab2', '#f78c6b'][k % 4]} />
              </mesh>
            </group>
          );
        })}
      </Spinner>
    </group>
  );
}

const MODELS: Record<string, (l: Landmark) => React.ReactElement> = {
  windmill: Windmill, water_tower: WaterTower, mast: Mast, lighthouse: Lighthouse, castle: Castle, wheel: BigWheel,
};

/** A label that keeps the same size on screen and shows through fog and walls: a game-style waypoint marker. */
function Beacon({ text, position, fade = false }: { text: string; position: [number, number, number]; fade?: boolean }) {
  const texture = useMemo(() => {
    const c = document.createElement('canvas');
    c.width = 512;
    c.height = 96;
    const g = c.getContext('2d')!;
    g.font = 'bold 44px system-ui, sans-serif';
    const w = Math.min(500, g.measureText(text).width + 40);
    g.fillStyle = 'rgba(15, 20, 32, 0.6)';
    g.beginPath();
    g.roundRect(256 - w / 2, 14, w, 68, 30);
    g.fill();
    g.fillStyle = '#ffffff';
    g.textAlign = 'center';
    g.textBaseline = 'middle';
    g.fillText(text, 256, 50);
    const t = new THREE.CanvasTexture(c);
    t.colorSpace = THREE.SRGBColorSpace;
    return t;
  }, [text]);
  useEffect(() => () => texture.dispose(), [texture]);
  return (
    <sprite position={position} scale={[0.2, 0.0375, 1]} renderOrder={10}>
      <spriteMaterial map={texture} transparent depthTest={false} depthWrite={false} sizeAttenuation={false} fog={fade} />
    </sprite>
  );
}

function HomePad() {
  return (
    <group>
      <mesh position={[0, 0, 0.02]}>
        <circleGeometry args={[2.5, 32]} />
        <meshStandardMaterial color="#3a3f47" roughness={0.9} />
      </mesh>
      <mesh position={[0, 0, 0.03]}>
        <ringGeometry args={[2.0, 2.3, 32]} />
        <meshStandardMaterial color="#ffd166" />
      </mesh>
      {[[-0.6, 0, 0.25, 1.8], [0.6, 0, 0.25, 1.8], [0, 0, 1.2, 0.25]].map(([x, y, w, d], k) => (
        <mesh key={k} position={[x, y, 0.035]}>
          <planeGeometry args={[w, d]} />
          <meshStandardMaterial color="#ffffff" />
        </mesh>
      ))}
    </group>
  );
}

/** 🪙 Coins and ⭐ stars: spinning, bobbing, gone once collected (the backend judges that on the true position). */
function Coins({ coins }: { coins: OwArea['coins'] }) {
  const small = useMemo(() => coins.filter((c) => c[4] === 1), [coins]);
  const big = useMemo(() => coins.filter((c) => c[4] > 1), [coins]);
  const coinRef = useRef<THREE.InstancedMesh>(null!);
  const starRef = useRef<THREE.InstancedMesh>(null!);
  const star = useMemo(() => {
    const shape = new THREE.Shape();
    for (let i = 0; i < 10; i++) {
      const r = i % 2 ? 0.45 : 1.0, a = (i / 10) * Math.PI * 2 + Math.PI / 2;
      if (i) shape.lineTo(Math.cos(a) * r, Math.sin(a) * r);
      else shape.moveTo(Math.cos(a) * r, Math.sin(a) * r);
    }
    const g = new THREE.ExtrudeGeometry(shape, { depth: 0.3, bevelEnabled: false });
    g.translate(0, 0, -0.15);
    return g;
  }, []);
  const m = useMemo(() => new THREE.Matrix4(), []);
  const q = useMemo(() => new THREE.Quaternion(), []);
  const spin = useMemo(() => new THREE.Quaternion(), []);
  const Z = useMemo(() => new THREE.Vector3(0, 0, 1), []);
  // a cylinder's axis is y (horizontal here: the coin already stands upright); the star is drawn flat in x-y, so stand
  // it up first (turn about x). Then both spin about the vertical (ENU z).
  const standStar = useMemo(() => new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), Math.PI / 2), []);
  const p = useMemo(() => new THREE.Vector3(), []);
  const sc = useMemo(() => new THREE.Vector3(), []);
  useFrame(() => {
    const t = sim.latest?.t_s ?? 0;
    const got = sim.coinsGot;
    const place = (mesh: THREE.InstancedMesh, list: OwArea['coins'], size: number, stand: THREE.Quaternion | null) => {
      list.forEach(([id, x, y, z], i) => {
        const hide = got.has(id);
        spin.setFromAxisAngle(Z, t * 2.5 + i);
        q.copy(spin);
        if (stand) q.multiply(stand);
        p.set(x, y, z + 0.15 * Math.sin(t * 2 + i));
        sc.setScalar(hide ? 0 : size);
        m.compose(p, q, sc);
        mesh.setMatrixAt(i, m);
      });
      mesh.instanceMatrix.needsUpdate = true;
    };
    if (coinRef.current) place(coinRef.current, small, 1, null);
    if (starRef.current) place(starRef.current, big, 1.6, standStar);
  });
  return (
    <group userData={{ noShadow: true }}>
      {small.length > 0 && (
        <instancedMesh ref={coinRef} args={[undefined, undefined, small.length]} frustumCulled={false} userData={{ noShadow: true }}>
          <cylinderGeometry args={[0.45, 0.45, 0.1, 20]} />
          <meshStandardMaterial color="#ffd166" metalness={0.6} roughness={0.25} emissive="#7a5a00" emissiveIntensity={0.4} />
        </instancedMesh>
      )}
      {big.length > 0 && (
        <instancedMesh ref={starRef} args={[star, undefined, big.length]} frustumCulled={false} userData={{ noShadow: true }}>
          <meshStandardMaterial color="#ffe14d" metalness={0.4} roughness={0.3} emissive="#ffb703" emissiveIntensity={0.8} />
        </instancedMesh>
      )}
    </group>
  );
}

/** 🎯 A tall glowing beam over the target (the trip's goal, or the quest's landmark), like a game's waypoint, and the
 *  planned route of a trip. */
function TargetBeam() {
  const beam = useRef<THREE.Group>(null!);
  const route = useMemo(() => {
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(8 * 3), 3));
    return g;
  }, []);
  const routeLine = useRef<THREE.Line>(null!);
  useFrame(() => {
    const tr = sim.latest?.travel;
    const t = tr ? { x: tr.goal[0], y: tr.goal[1] } : navTarget.current;
    beam.current.visible = !!t;
    if (t) {
      beam.current.position.set(t.x, t.y, 0);
      const k = 1 + 0.08 * Math.sin((sim.latest?.t_s ?? 0) * 4);
      beam.current.scale.set(k, k, 1);
    }
    routeLine.current.visible = !!tr;
    if (tr) {
      const a = route.attributes.position as THREE.BufferAttribute;
      const pts = tr.route.slice(0, 8);
      pts.forEach(([x, y], i) => a.setXYZ(i, x, y, tr.cruise_alt_m));
      a.needsUpdate = true;
      route.setDrawRange(0, pts.length);
      route.computeBoundingSphere();
    }
  });
  return (
    <group>
      <group ref={beam}>
        <mesh position={[0, 0, 60]} rotation={[Math.PI / 2, 0, 0]}>
          <cylinderGeometry args={[0.6, 0.6, 120, 12, 1, true]} />
          <meshBasicMaterial color="#ffd166" transparent opacity={0.35} depthWrite={false} side={THREE.DoubleSide} fog={false} />
        </mesh>
        <mesh position={[0, 0, 0.1]}>
          <ringGeometry args={[2.2, 3.0, 40]} />
          <meshBasicMaterial color="#ffd166" transparent opacity={0.8} depthWrite={false} />
        </mesh>
      </group>
      <line ref={routeLine as never}>
        <primitive object={route} attach="geometry" />
        <lineBasicMaterial color="#4cc9f0" transparent opacity={0.8} />
      </line>
    </group>
  );
}

/** 📦 Delivery pads (green = depot, blue = places, yellow = where to go now), red no-fly cylinders over village
 *  centres, and the parcel hanging under the drone while it carries one. */
function DeliveryLayer() {
  const { delivery: info } = useSimUi();
  const parcel = useRef<THREE.Mesh>(null!);
  const pads = useRef<THREE.Group>(null!);
  useFrame(() => {
    const st = sim.latest;
    const carrying = !!st?.delivery && st.delivery.carrying_kg > 0;
    parcel.current.visible = carrying;
    if (carrying && st) parcel.current.position.set(st.pos_m[0], st.pos_m[1], st.pos_m[2] - 0.35);
    const tid = st?.delivery?.target?.id;
    if (!pads.current) return; // no deliveries: the pads aren't drawn (this used to throw every frame and freeze the view)
    pads.current.children.forEach((c) => {
      const on = c.userData.id === tid;
      ((c as THREE.Mesh).material as THREE.MeshBasicMaterial).color.set(on ? '#ffd166' : c.userData.kind === 'depot' ? '#06d6a0' : '#4cc9f0');
    });
  });
  return (
    <group>
      <mesh ref={parcel} visible={false}>
        <boxGeometry args={[0.22, 0.22, 0.18]} />
        <meshStandardMaterial color="#b07a46" roughness={0.9} />
      </mesh>
      {info && (
        <>
          <group ref={pads}>
            {info.places.map((p) => (
              <mesh key={p.id} position={[p.x_m, p.y_m, 0.04]} userData={{ id: p.id, kind: p.kind }}>
                <ringGeometry args={[info.pad_radius_m - 0.5, info.pad_radius_m, 32]} />
                <meshBasicMaterial color="#4cc9f0" transparent opacity={0.9} />
              </mesh>
            ))}
          </group>
          {info.places.filter((p) => p.kind !== 'depot').map((p) => (
            <Beacon key={`b${p.id}`} text={`📦 ${p.name.replace(/^the /, '')}`} position={[p.x_m, p.y_m, 3]} fade />
          ))}
          {info.zones.map((z) => (
            <group key={z.name + z.x_m}>
              <mesh position={[z.x_m, z.y_m, 15]} rotation={[Math.PI / 2, 0, 0]}>
                <cylinderGeometry args={[z.radius_m, z.radius_m, 30, 40, 1, true]} />
                <meshBasicMaterial color="#ef476f" transparent opacity={0.12} depthWrite={false} side={THREE.DoubleSide} />
              </mesh>
              <Beacon text={`⛔ ${z.name} (no-fly)`} position={[z.x_m, z.y_m, 32]} fade />
            </group>
          ))}
        </>
      )}
    </group>
  );
}

/** Fetch the square of chunks around the drone whenever it is a chunk or more away from the last centre. */
function useChunks(info: OpenWorldInfo): OwArea | null {
  const [area, setArea] = useState<OwArea | null>(null);
  const busy = useRef(false);
  const centre = useRef<[number, number] | null>(null);
  const version = useRef(0);
  useEffect(() => {
    let alive = true;
    centre.current = null; // a (re)start always fetches
    const check = () => {
      const p = sim.latest?.pos_m ?? [0, 0, 0];
      const cx = Math.floor(p[0] / info.chunk_m), cy = Math.floor(p[1] / info.chunk_m);
      const c = centre.current;
      if (busy.current || (c && Math.abs(cx - c[0]) < 1 && Math.abs(cy - c[1]) < 1)) return;
      busy.current = true;
      fetch(`/api/openworld/chunks?cx=${cx}&cy=${cy}&r=${LOAD_RADIUS}`)
        .then((r) => r.json() as Promise<OwChunk[]>)
        .then((chunks) => {
          if (!alive) return;
          centre.current = [cx, cy];
          const a = assemble(info, chunks, cx, cy, ++version.current);
          owArea.current = a;
          owArea.listeners.forEach((fn) => fn());
          setArea(a);
        })
        .catch(() => undefined)
        .finally(() => { busy.current = false; });
    };
    check();
    const id = window.setInterval(check, 500);
    return () => {
      alive = false;
      window.clearInterval(id);
      owArea.current = null;
      owArea.listeners.forEach((fn) => fn());
    };
  }, [info]);
  return area;
}

export default function OpenWorld({ info }: { info: OpenWorldInfo }) {
  const area = useChunks(info);
  const { trail } = useSimUi();
  const noLabels = !!trail?.chapter.hide.includes('beacons'); // 🗺 the clue chapter: find them by sight
  return (
    <group>
      {area && (
        <>
          <Ground a={area} cellM={info.cell_m} />
          <Trees key={`t${area.version}`} trees={area.trees} />
          <Houses key={`h${area.version}`} houses={area.houses} />
          <Coins key={`c${area.version}`} coins={area.coins} />
        </>
      )}
      <HomePad />
      <TargetBeam />
      <DeliveryLayer />
      <TrailView />
      <ChaseLayer />
      <AvoidLayer />
      <Beacon text="🏠 Home" position={[0, 0, 4]} />
      {info.landmarks.map((l) => {
        const Model = MODELS[l.id];
        return (
          <group key={l.id}>
            {Model && <Model {...l} />}
            {!noLabels && <Beacon text={`${l.icon} ${l.name.replace(/^the /, '')}`} position={[l.x_m, l.y_m, l.height_m + 3]} />}
          </group>
        );
      })}
    </group>
  );
}
