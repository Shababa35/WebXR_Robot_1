import { NavGrid } from './grid';
import type { WorldPoint } from './planner';

/**
 * Simple wheel–snow traction model.
 *
 * Why a stuck robot can be rescued by a remote operator without any physical help:
 *  1. Wheel spin digs in. Throttle above ~70 % of the allowed speed in deep snow
 *     increases "sinkage", which makes the robot slip even more. A gentle, steady
 *     throttle (≤ 50 %) lets the tyres grip and slowly climb back out.
 *  2. Packed tracks. Snow the wheels have already rolled over is compacted and gives
 *     much better grip, so reversing along the robot's own tracks is the easiest way out.
 *
 * The autonomous recovery uses fixed, aggressive open-loop commands (rock / hard reverse /
 * rotate), so in deep snow it digs itself in. The XR operator sees the tracks, a traction
 * read-out and a suggested escape line, feels wheel spin as controller vibration, and can
 * feather the analog thumbstick — a closed loop the robot alone does not have.
 */

export interface TractionState {
  /** 0 = full grip, 1 = no grip */
  slip: number;
  /** 0..1 how deep the wheels have dug in */
  sinkage: number;
  /** 0..1 compaction of the snow under the robot */
  packed: number;
  /** commanded speed / allowed speed for this terrain */
  throttle: number;
  /** wheels are spinning hard enough to dig in */
  digging: boolean;
  /** throttle is in the gentle band that lets the robot climb out */
  gentle: boolean;
  onDeepSnow: boolean;
}

export const GENTLE_MAX = 0.5;
export const DIG_MIN = 0.7;

export class TractionModel {
  sinkage = 0;
  /** Called when a cell's compaction changes, so the scene can draw tracks */
  onPacked?: (c: number, r: number, amount: number) => void;
  private packed: Float32Array;

  constructor(private grid: NavGrid) {
    this.packed = new Float32Array(grid.cols * grid.rows);
  }

  reset(): void {
    this.packed.fill(0);
    this.sinkage = 0;
  }

  packedAt(x: number, z: number): number {
    const c = this.grid.worldToCol(x);
    const r = this.grid.worldToRow(z);
    return this.grid.inBounds(c, r) ? this.packed[r * this.grid.cols + c] : 0;
  }

  /** Mark the snow along a line as compacted, e.g. the tracks the robot made driving in. */
  seedTrack(from: WorldPoint, to: WorldPoint, amount = 0.8): void {
    const steps = Math.ceil(Math.hypot(to.x - from.x, to.z - from.z) / 0.25);
    for (let i = 0; i <= steps; i++) {
      const t = i / Math.max(1, steps);
      this.addPacking(from.x + (to.x - from.x) * t, from.z + (to.z - from.z) * t, amount, true);
    }
  }

  /** Wheels compact the deep snow they actually roll over. Call with this frame's displacement. */
  pack(x: number, z: number, moved: number): void {
    if (moved > 0) this.addPacking(x, z, moved * 0.3, false);
  }

  private addPacking(x: number, z: number, amount: number, absolute: boolean): void {
    const c = this.grid.worldToCol(x);
    const r = this.grid.worldToRow(z);
    if (!this.grid.inBounds(c, r) || this.grid.cells[r][c].type !== 'deepSnow') return;
    const i = r * this.grid.cols + c;
    const before = this.packed[i];
    const after = Math.min(1, absolute ? Math.max(before, amount) : before + amount);
    this.packed[i] = after;
    // Only notify on visible steps to avoid redrawing every frame
    if (Math.floor(after * 10) !== Math.floor(before * 10)) this.onPacked?.(c, r, after);
  }

  /**
   * Effective slip for this frame.
   * @param throttle |commanded speed| / allowed speed on this terrain
   * @param globalSlip the "snow slipperiness" slider (0..1)
   */
  update(x: number, z: number, throttle: number, globalSlip: number, dt: number): TractionState {
    const cell = this.grid.cellAtWorld(x, z);
    const packed = this.packedAt(x, z);
    const onDeepSnow = cell.type === 'deepSnow';
    const gentle = throttle > 0.05 && throttle <= GENTLE_MAX;
    const hard = throttle >= DIG_MIN;
    // How soft / loose the snow is (slider): firm snow (≤ 0.2) doesn't dig in at all
    const softness = Math.min(1, Math.max(0, (globalSlip - 0.2) / 0.5));

    // Base terrain slip (same blend as before), reduced on packed tracks
    let slip = cell.slip * 0.45 + globalSlip * cell.slip;
    slip *= 1 - 0.65 * packed;

    if (onDeepSnow) {
      if (hard && slip > 0.3) {
        // Spinning wheels throw snow out from under the tyres and dig in
        this.sinkage = Math.min(1, this.sinkage + dt * 0.7 * (throttle - 0.5) * softness);
      } else if (gentle) {
        // Slow steady torque lets the tyres climb onto the compacted snow
        this.sinkage = Math.max(0, this.sinkage - dt * 0.18);
      }
    } else {
      this.sinkage = Math.max(0, this.sinkage - dt * 0.8);
    }

    if (gentle) {
      slip *= 0.7;
    } else if (throttle > 0.8 && (onDeepSnow || cell.type === 'ice')) {
      // Full throttle breaks traction (wheel spin churns snow / polishes ice)
      slip += (1 - slip) * 0.25 * softness;
    }
    slip += this.sinkage * 0.3 * softness;
    slip = Math.min(0.98, Math.max(0, slip));

    return {
      slip,
      sinkage: this.sinkage,
      packed,
      throttle,
      digging: onDeepSnow && hard && slip > 0.6,
      gentle,
      onDeepSnow,
    };
  }

  /**
   * Suggested escape route for the operator: cheapest way (Dijkstra) from the robot to the
   * nearest cell that is safe for handover. Packed track cells are much cheaper, so the
   * route usually follows the robot's own tracks.
   */
  escapeRoute(x: number, z: number, maxRadius = 14): WorldPoint[] {
    const g = this.grid;
    const sc = g.worldToCol(x);
    const sr = g.worldToRow(z);
    if (!g.inBounds(sc, sr)) return [];
    if (g.isSafeForHandover(x, z)) return [];

    const N = g.cols * g.rows;
    const dist = new Float64Array(N).fill(Infinity);
    const prev = new Int32Array(N).fill(-1);
    const done = new Uint8Array(N);
    const start = sr * g.cols + sc;
    dist[start] = 0;
    // Small search area, so a simple array scan is fast enough
    const frontier: number[] = [start];

    while (frontier.length) {
      let bi = 0;
      for (let i = 1; i < frontier.length; i++) if (dist[frontier[i]] < dist[frontier[bi]]) bi = i;
      const u = frontier.splice(bi, 1)[0];
      if (done[u]) continue;
      done[u] = 1;
      const c = u % g.cols;
      const r = Math.floor(u / g.cols);
      if (u !== start && g.isSafeForHandover(g.colToWorld(c), g.rowToWorld(r))) {
        const out: WorldPoint[] = [];
        for (let k = u; k !== -1; k = prev[k]) {
          out.push({ x: g.colToWorld(k % g.cols), z: g.rowToWorld(Math.floor(k / g.cols)) });
        }
        out.reverse();
        out[0] = { x, z };
        return out;
      }
      for (let dc = -1; dc <= 1; dc++) {
        for (let dr = -1; dr <= 1; dr++) {
          if (!dc && !dr) continue;
          const nc = c + dc;
          const nr = r + dr;
          if (!g.inBounds(nc, nr) || Math.abs(nc - sc) > maxRadius || Math.abs(nr - sr) > maxRadius) continue;
          const cell = g.cells[nr][nc];
          if (!Number.isFinite(cell.cost)) continue;
          if (dc && dr && (!Number.isFinite(g.cells[r][nc].cost) || !Number.isFinite(g.cells[nr][c].cost))) continue;
          const v = nr * g.cols + nc;
          const packed = this.packed[v];
          const terrain = cell.type === 'deepSnow' ? cell.cost * (1 - 0.8 * packed) : cell.cost;
          const nd = dist[u] + Math.hypot(dc, dr) * terrain;
          if (nd < dist[v]) {
            dist[v] = nd;
            prev[v] = u;
            frontier.push(v);
          }
        }
      }
    }
    return [];
  }
}
