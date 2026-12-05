// Compass maths shared by the navigation HUD and the trail. Compass = degrees clockwise from north; the simulator's
// angles are counter-clockwise from east (ENU).

export const DIRS = ['N', 'NE', 'E', 'SE', 'S', 'SW', 'W', 'NW'];
const DIR_WORDS = ['north', 'north-east', 'east', 'south-east', 'south', 'south-west', 'west', 'north-west'];

/** Compass heading of the nose: degrees clockwise from north (the sim's yaw is counter-clockwise from east). */
export function headingDeg(yawRad: number): number {
  return (((90 - (yawRad * 180) / Math.PI) % 360) + 360) % 360;
}

/** Bearing from (x, y) to (tx, ty): degrees clockwise from north. */
export function bearingDeg(x: number, y: number, tx: number, ty: number): number {
  return (((Math.atan2(tx - x, ty - y) * 180) / Math.PI) % 360 + 360) % 360;
}

export const wrap180 = (d: number) => ((((d + 180) % 360) + 360) % 360) - 180;
export const dirName = (deg: number) => DIR_WORDS[Math.round(deg / 45) % 8];
export const pad3 = (deg: number) => String(Math.round(deg) % 360).padStart(3, '0');

/** "Turn left 40° (Q)" / "Straight ahead". */
export function turnHint(turn: number): string {
  return Math.abs(turn) < 8 ? 'Straight ahead: fly forward!' : `Turn ${turn > 0 ? 'right' : 'left'} ${Math.round(Math.abs(turn))}° (${turn > 0 ? 'E' : 'Q'})`;
}
