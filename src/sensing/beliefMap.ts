import { NavGrid, WORLD, CELL_SIZE, DEFAULT_ZONES, type GridCell } from '../navigation/grid';
import type { GridPoint } from '../navigation/planner';
import { beamEnd, type LidarScan, type Pose2D } from './lidar';

export type MapMode = 'known' | 'unknown';

const L_HIT = 0.85;
const L_MISS = -0.35;
const L_MIN = -2;
const L_MAX = 4;
const L_OCC = 1.2; // become an obstacle above this
const L_FREE = 0.3; // stop being an obstacle below this

/**
 * The robot's own map (its "global costmap"). The planner only ever sees this map.
 *
 * known   – starts as a copy of the static map (walls, snow, ice); lidar adds anything new,
 *           e.g. the brick that isn't on the map.
 * unknown – starts empty. Obstacles appear only when the lidar sees them; snow/ice are
 *           learned when the robot drives on them and its wheels slip.
 *
 * Each cell keeps a log-odds occupancy value, as in a standard occupancy grid: every lidar
 * hit raises it, every beam passing through lowers it. One false return from a snowflake
 * is not enough to create an obstacle, and later beams clear it again.
 */
export class BeliefMap {
  mode: MapMode = 'known';
  grid!: NavGrid;
  private logOdds!: Float32Array;
  private pinned!: Uint8Array; // walls that came with the static map
  private fromLidar!: Uint8Array; // obstacles the lidar discovered
  private observed!: Uint8Array; // touched by at least one beam
  private learned!: Uint8Array; // terrain learned from wheel slip
  private terrain!: GridCell[]; // what a cell is when it isn't a lidar obstacle

  constructor(mode: MapMode = 'known') {
    this.reset(mode);
  }

  reset(mode: MapMode = this.mode): void {
    this.mode = mode;
    this.grid = new NavGrid(WORLD, CELL_SIZE, mode === 'known' ? DEFAULT_ZONES : []);
    const n = this.grid.cols * this.grid.rows;
    this.logOdds = new Float32Array(n);
    this.pinned = new Uint8Array(n);
    this.fromLidar = new Uint8Array(n);
    this.observed = new Uint8Array(n);
    this.learned = new Uint8Array(n);
    this.terrain = [];
    for (let r = 0; r < this.grid.rows; r++) {
      for (let c = 0; c < this.grid.cols; c++) {
        const cell = this.grid.cells[r][c];
        const i = r * this.grid.cols + c;
        this.terrain[i] = { ...cell };
        if (cell.type === 'obstacle') {
          this.pinned[i] = 1;
          this.logOdds[i] = L_MAX;
        }
      }
    }
  }

  private idx(c: number, r: number): number {
    return r * this.grid.cols + c;
  }

  isOccupied(c: number, r: number): boolean {
    return !this.grid.inBounds(c, r) || this.grid.cells[r][c].type === 'obstacle';
  }
  isLidarObstacle(c: number, r: number): boolean {
    return this.grid.inBounds(c, r) && this.fromLidar[this.idx(c, r)] === 1;
  }
  isObserved(c: number, r: number): boolean {
    return this.grid.inBounds(c, r) && this.observed[this.idx(c, r)] === 1;
  }
  isLearned(c: number, r: number): boolean {
    return this.grid.inBounds(c, r) && this.learned[this.idx(c, r)] === 1;
  }

  /** Number of cells the lidar has observed (for the evaluation panel). */
  observedCount(): number {
    let n = 0;
    for (const v of this.observed) n += v;
    return n;
  }

  /**
   * Insert a scan taken from the ESTIMATED pose. Returns the cells that just became
   * obstacles, so the caller can replan if they block the path.
   */
  integrate(scan: LidarScan, pose: Pose2D): GridPoint[] {
    const g = this.grid;
    const added: GridPoint[] = [];
    const touch = (c: number, r: number, delta: number) => {
      if (!g.inBounds(c, r)) return;
      const i = this.idx(c, r);
      this.observed[i] = 1;
      if (this.pinned[i]) return;
      const before = this.logOdds[i];
      const after = Math.min(L_MAX, Math.max(L_MIN, before + delta));
      this.logOdds[i] = after;
      const isObs = g.cells[r][c].type === 'obstacle';
      if (!isObs && after > L_OCC) {
        g.cells[r][c] = { type: 'obstacle', cost: Infinity, slip: 1 };
        this.fromLidar[i] = 1;
        added.push({ c, r });
      } else if (isObs && this.fromLidar[i] && after < L_FREE) {
        g.cells[r][c] = { ...this.terrain[i] };
        this.fromLidar[i] = 0;
      }
    };

    const step = g.cellSize * 0.3;
    for (let b = 0; b < scan.ranges.length; b++) {
      const range = scan.ranges[b];
      const hit = range < scan.maxRange - 1e-3;
      const theta = pose.yaw + scan.angles[b];
      const sx = Math.sin(theta);
      const sz = Math.cos(theta);
      // Free space along the beam (stop a little before the hit)
      let lastC = NaN;
      let lastR = NaN;
      const hitC = hit ? g.worldToCol(pose.x + sx * (range + 0.05)) : NaN;
      const hitR = hit ? g.worldToRow(pose.z + sz * (range + 0.05)) : NaN;
      for (let d = 0.3; d < range - 0.1; d += step) {
        const c = g.worldToCol(pose.x + sx * d);
        const r = g.worldToRow(pose.z + sz * d);
        if ((c === lastC && r === lastR) || (c === hitC && r === hitR)) continue;
        lastC = c;
        lastR = r;
        touch(c, r, L_MISS);
      }
      if (hit) {
        const end = beamEnd(pose, scan.angles[b], range + 0.05);
        touch(g.worldToCol(end.x), g.worldToRow(end.z), L_HIT);
      }
    }
    return added;
  }

  /** The cell the robot stands in can't be an obstacle: clear it if a mapping error put one there. */
  clearAt(x: number, z: number): void {
    const g = this.grid;
    const c = g.worldToCol(x);
    const r = g.worldToRow(z);
    if (!g.inBounds(c, r)) return;
    // Only when the robot is clearly inside the cell (≥ 0.35 m from its edges). Right next
    // to a wall the estimate can be a few cm inside the wall cell, and clearing it would
    // punch a hole in a real wall.
    const fx = x - (g.bounds.minX + c * g.cellSize);
    const fz = z - (g.bounds.minZ + r * g.cellSize);
    const m = 0.35;
    if (fx < m || fz < m || fx > g.cellSize - m || fz > g.cellSize - m) return;
    const i = this.idx(c, r);
    if (this.pinned[i]) return;
    this.logOdds[i] = L_MIN;
    if (this.fromLidar[i]) {
      g.cells[r][c] = { ...this.terrain[i] };
      this.fromLidar[i] = 0;
    }
  }

  /** Bumper hit: mark the cell in front of the robot as an obstacle. Returns true if new. */
  markObstacle(x: number, z: number): boolean {
    const g = this.grid;
    const c = g.worldToCol(x);
    const r = g.worldToRow(z);
    if (!g.inBounds(c, r) || g.cells[r][c].type === 'obstacle') return false;
    const i = this.idx(c, r);
    this.logOdds[i] = L_MAX;
    this.observed[i] = 1;
    this.fromLidar[i] = 1;
    g.cells[r][c] = { type: 'obstacle', cost: Infinity, slip: 1 };
    return true;
  }

  /**
   * Proprioception: when the wheels slip a lot, the robot learns that the cell under it
   * is deep snow or ice (a 2D lidar can't see that). Returns true if the map changed.
   */
  learnTerrain(x: number, z: number, slip: number): boolean {
    const type = slip > 0.7 ? 'deepSnow' : slip > 0.3 ? 'ice' : null;
    if (!type) return false;
    const g = this.grid;
    const c0 = g.worldToCol(x);
    const r0 = g.worldToRow(z);
    // Snow and ice come in patches, so mark the cells around the robot too. This stops the
    // robot from re-entering the same patch one cell over (zigzag paths).
    let changed = false;
    for (let dr = -1; dr <= 1; dr++) {
      for (let dc = -1; dc <= 1; dc++) {
        if (this.learnCell(c0 + dc, r0 + dr, type)) changed = true;
      }
    }
    return changed;
  }

  private learnCell(c: number, r: number, type: 'deepSnow' | 'ice'): boolean {
    const g = this.grid;
    if (!g.inBounds(c, r)) return false;
    const i = this.idx(c, r);
    const current = this.terrain[i].type;
    if (current === 'deepSnow' || (current === 'ice' && type === 'ice')) return false;
    const cell: GridCell = type === 'deepSnow' ? { type, cost: 12, slip: 0.75 } : { type, cost: 4, slip: 0.45 };
    this.terrain[i] = cell;
    this.learned[i] = 1;
    if (g.cells[r][c].type !== 'obstacle') g.cells[r][c] = { ...cell };
    return true;
  }
}
