import { NavGrid } from '../navigation/grid';

export interface Pose2D {
  x: number;
  z: number;
  yaw: number;
}

export interface LidarScan {
  /** Beam angle relative to the robot heading (radians) */
  angles: Float32Array;
  /** Measured range in metres; maxRange means "no return" */
  ranges: Float32Array;
  maxRange: number;
}

/** Standard normal random number (Box–Muller). */
export function gaussian(): number {
  let u = 0;
  while (u === 0) u = Math.random();
  return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * Math.random());
}

/**
 * Simulated 360° 2D lidar (20 m range, like the long-range units on delivery robots; the Andino's RPLidar A1 reaches 12 m).
 * Rays are traced through the TRUE world grid with an exact grid traversal (DDA),
 * then range noise and false returns from falling snowflakes are added.
 * Only obstacles (walls, the brick, the world edge) reflect the beam; a 2D lidar
 * mounted above the ground cannot see snow or ice on the ground.
 */
export class Lidar {
  readonly angles: Float32Array;

  constructor(
    readonly beams = 120,
    readonly maxRange = 20,
    readonly rangeNoise = 0.02,
    /** Chance per beam of a false short return from a snowflake */
    public snowReturnRate = 0.02,
  ) {
    this.angles = new Float32Array(beams);
    for (let i = 0; i < beams; i++) this.angles[i] = (i / beams) * Math.PI * 2;
  }

  scan(truth: NavGrid, pose: Pose2D): LidarScan {
    const ranges = new Float32Array(this.beams);
    for (let i = 0; i < this.beams; i++) {
      const theta = pose.yaw + this.angles[i];
      let r = raycast(truth, pose.x, pose.z, Math.sin(theta), Math.cos(theta), this.maxRange);
      if (r < this.maxRange) r = Math.max(0.05, r + gaussian() * this.rangeNoise);
      if (Math.random() < this.snowReturnRate) r = 0.3 + Math.random() * (Math.min(r, this.maxRange) - 0.3);
      ranges[i] = Math.min(r, this.maxRange);
    }
    return { angles: this.angles, ranges, maxRange: this.maxRange };
  }
}

function blocked(grid: NavGrid, c: number, r: number): boolean {
  return !grid.inBounds(c, r) || !Number.isFinite(grid.cells[r][c].cost);
}

/**
 * Exact distance along a ray to the first blocked grid cell (Amanatides–Woo traversal).
 * Returns maxRange if nothing is hit. Leaving the map counts as a hit (world edge).
 */
export function raycast(
  grid: NavGrid,
  x0: number,
  z0: number,
  dx: number,
  dz: number,
  maxRange: number,
): number {
  const cs = grid.cellSize;
  let c = grid.worldToCol(x0);
  let r = grid.worldToRow(z0);
  if (blocked(grid, c, r)) return 0;
  const stepC = dx > 0 ? 1 : -1;
  const stepR = dz > 0 ? 1 : -1;
  const cellMinX = grid.bounds.minX + c * cs;
  const cellMinZ = grid.bounds.minZ + r * cs;
  let tMaxX = dx !== 0 ? ((dx > 0 ? cellMinX + cs : cellMinX) - x0) / dx : Infinity;
  let tMaxZ = dz !== 0 ? ((dz > 0 ? cellMinZ + cs : cellMinZ) - z0) / dz : Infinity;
  const tDeltaX = dx !== 0 ? cs / Math.abs(dx) : Infinity;
  const tDeltaZ = dz !== 0 ? cs / Math.abs(dz) : Infinity;

  for (;;) {
    let t: number;
    if (tMaxX < tMaxZ) {
      t = tMaxX;
      tMaxX += tDeltaX;
      c += stepC;
    } else {
      t = tMaxZ;
      tMaxZ += tDeltaZ;
      r += stepR;
    }
    if (t > maxRange) return maxRange;
    if (blocked(grid, c, r)) return t;
  }
}

/** World coordinates of a beam's end point as seen from `pose`. */
export function beamEnd(pose: Pose2D, angle: number, range: number): { x: number; z: number } {
  const theta = pose.yaw + angle;
  return { x: pose.x + Math.sin(theta) * range, z: pose.z + Math.cos(theta) * range };
}
