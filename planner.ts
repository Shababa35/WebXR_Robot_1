import { NavGrid } from './grid';

export interface GridPoint {
  c: number;
  r: number;
}

export interface WorldPoint {
  x: number;
  z: number;
}

/**
 * winter   – A* using terrain costs (deep snow / ice are expensive)
 * direct   – A* treating every walkable cell the same (shortest obstacle-free path)
 * straight – Exercise 5 baseline: straight line start → goal, ignores the map
 */
export type PlanMode = 'winter' | 'direct' | 'straight';

export interface PlanResult {
  path: WorldPoint[];
  gridPath: GridPoint[];
  riskyCrossings: number;
  /** Grid cells on the path that are obstacles (only non-zero for 'straight') */
  obstacleCrossings: number;
  length: number;
  /** Sum of terrain cost along the path (what the winter planner minimises) */
  cost: number;
  /** Nodes popped from the open list (0 for 'straight') */
  expanded: number;
  mode: PlanMode;
}

// ---------------------------------------------------------------------------
// Exercise 5 baseline: straight line planner (port of interpolate_coordinates)
// ---------------------------------------------------------------------------

/** Points on the straight line between start and end, `increment` metres apart. */
export function interpolateCoordinates(
  start: WorldPoint,
  end: WorldPoint,
  increment = 0.1,
): WorldPoint[] {
  const dx = end.x - start.x;
  const dz = end.z - start.z;
  const distance = Math.hypot(dx, dz);
  const steps = Math.max(1, Math.floor(distance / increment));
  const points: WorldPoint[] = [];
  for (let i = 0; i <= steps; i++) {
    const t = i / steps;
    points.push({ x: start.x + t * dx, z: start.z + t * dz });
  }
  return points;
}

export function planStraightLine(grid: NavGrid, start: WorldPoint, goal: WorldPoint): PlanResult {
  const path = interpolateCoordinates(start, goal, 0.1);
  // Unique grid cells the line passes through, for the evaluation metrics
  const gridPath: GridPoint[] = [];
  const seen = new Set<string>();
  for (const p of path) {
    const c = grid.worldToCol(p.x);
    const r = grid.worldToRow(p.z);
    const k = `${c},${r}`;
    if (!seen.has(k) && grid.inBounds(c, r)) {
      seen.add(k);
      gridPath.push({ c, r });
    }
  }
  const obstacleCrossings = gridPath.filter((p) => grid.cells[p.r][p.c].type === 'obstacle').length;
  const result: PlanResult = {
    path,
    gridPath,
    riskyCrossings: countRisky(gridPath, grid),
    obstacleCrossings,
    length: pathLength(path),
    cost: obstacleCrossings > 0 ? Infinity : pathCost(gridPath, grid),
    expanded: 0,
    mode: 'straight',
  };
  log(result, 0);
  return result;
}

// ---------------------------------------------------------------------------
// A* on the 8-connected nav grid
// ---------------------------------------------------------------------------

const SQRT2 = Math.SQRT2;
/** Extra cost for cells right next to an obstacle */
const INFLATION_COST = 3;

/**
 * Octile distance: exact cost of the shortest 8-connected path on an empty grid
 * when straight steps cost 1 and diagonal steps cost √2. The cheapest cell cost is 1
 * (clear ground, not next to a wall), so this never overestimates → A* stays optimal.
 */
function heuristic(a: GridPoint, b: GridPoint): number {
  const dc = Math.abs(a.c - b.c);
  const dr = Math.abs(a.r - b.r);
  return Math.max(dc, dr) + (SQRT2 - 1) * Math.min(dc, dr);
}

const DIRS: [number, number][] = [
  [1, 0], [-1, 0], [0, 1], [0, -1],
  [1, 1], [1, -1], [-1, 1], [-1, -1],
];

/** Minimal binary min-heap keyed on f, so each pop is O(log n) instead of sorting. */
class MinHeap {
  private items: { idx: number; f: number }[] = [];
  get size(): number {
    return this.items.length;
  }
  push(idx: number, f: number): void {
    const a = this.items;
    a.push({ idx, f });
    let i = a.length - 1;
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (a[p].f <= a[i].f) break;
      [a[p], a[i]] = [a[i], a[p]];
      i = p;
    }
  }
  pop(): { idx: number; f: number } {
    const a = this.items;
    const top = a[0];
    const last = a.pop()!;
    if (a.length > 0) {
      a[0] = last;
      let i = 0;
      for (;;) {
        const l = i * 2 + 1;
        const r = l + 1;
        let m = i;
        if (l < a.length && a[l].f < a[m].f) m = l;
        if (r < a.length && a[r].f < a[m].f) m = r;
        if (m === i) break;
        [a[m], a[i]] = [a[i], a[m]];
        i = m;
      }
    }
    return top;
  }
}

function walkable(grid: NavGrid, c: number, r: number): boolean {
  return grid.inBounds(c, r) && Number.isFinite(grid.cells[r][c].cost);
}

/**
 * A* planner.
 * mode 'winter': step cost = distance × terrain cost (clear 1, ice 4, deep snow 12).
 * mode 'direct': step cost = distance only (still never enters obstacles).
 * Obstacle cells are impassable, and diagonal moves may not squeeze between
 * two blocked cells or clip an obstacle corner.
 */
export function planPath(
  grid: NavGrid,
  start: WorldPoint,
  goal: WorldPoint,
  mode: PlanMode | boolean,
): PlanResult | null {
  // Backwards compatible: true = winter, false = direct
  const m: PlanMode = typeof mode === 'boolean' ? (mode ? 'winter' : 'direct') : mode;
  if (m === 'straight') return planStraightLine(grid, start, goal);

  const t0 = performance.now();
  const sc = grid.worldToCol(start.x);
  const sr = grid.worldToRow(start.z);
  const gc = grid.worldToCol(goal.x);
  const gr = grid.worldToRow(goal.z);

  // The robot's own cell can't really be an obstacle (it is standing there), so only the
  // goal has to be free. This keeps planning working if a mapping error marks it blocked.
  if (!grid.inBounds(sc, sr) || !walkable(grid, gc, gr)) {
    console.warn(`[planner] ${m}: start out of bounds or goal blocked`);
    return null;
  }

  const N = grid.cols * grid.rows;
  const id = (c: number, r: number) => r * grid.cols + c;

  // Inflation layer (like Nav2's): cells touching an obstacle cost extra, so paths keep
  // a safety margin from walls and the 1.2 m wide robot doesn't clip corners.
  const inflation = new Float32Array(N);
  for (let r = 0; r < grid.rows; r++) {
    for (let c = 0; c < grid.cols; c++) {
      if (!walkable(grid, c, r)) continue;
      for (const [dc, dr] of DIRS) {
        if (!walkable(grid, c + dc, r + dr)) {
          inflation[id(c, r)] = INFLATION_COST;
          break;
        }
      }
    }
  }
  const gScore = new Float64Array(N).fill(Infinity);
  const parent = new Int32Array(N).fill(-1);
  const closed = new Uint8Array(N);
  const goalPt = { c: gc, r: gr };

  const open = new MinHeap();
  const startId = id(sc, sr);
  const goalId = id(gc, gr);
  gScore[startId] = 0;
  open.push(startId, heuristic({ c: sc, r: sr }, goalPt));
  let expanded = 0;

  while (open.size > 0) {
    const { idx } = open.pop();
    if (closed[idx]) continue; // stale heap entry
    closed[idx] = 1;
    expanded++;

    if (idx === goalId) {
      const gridPath: GridPoint[] = [];
      for (let cur = idx; cur !== -1; cur = parent[cur]) {
        gridPath.push({ c: cur % grid.cols, r: Math.floor(cur / grid.cols) });
      }
      gridPath.reverse();
      const path = gridPath.map((p) => ({ x: grid.colToWorld(p.c), z: grid.rowToWorld(p.r) }));
      // Keep the real start/goal positions instead of cell centres
      path[0] = { x: start.x, z: start.z };
      path[path.length - 1] = { x: goal.x, z: goal.z };
      const result: PlanResult = {
        path,
        gridPath,
        riskyCrossings: countRisky(gridPath, grid),
        obstacleCrossings: 0,
        length: pathLength(path),
        cost: gScore[idx],
        expanded,
        mode: m,
      };
      log(result, performance.now() - t0);
      return result;
    }

    const c = idx % grid.cols;
    const r = Math.floor(idx / grid.cols);

    for (const [dc, dr] of DIRS) {
      const nc = c + dc;
      const nr = r + dr;
      if (!walkable(grid, nc, nr)) continue;
      const diagonal = dc !== 0 && dr !== 0;
      // No corner cutting: both orthogonal neighbours must be free for a diagonal step
      if (diagonal && (!walkable(grid, c + dc, r) || !walkable(grid, c, r + dr))) continue;

      const nid = id(nc, nr);
      if (closed[nid]) continue;
      const step = diagonal ? SQRT2 : 1;
      const terrain = (m === 'winter' ? grid.cells[nr][nc].cost : 1) + inflation[nid];
      const g = gScore[idx] + step * terrain;
      if (g < gScore[nid]) {
        gScore[nid] = g;
        parent[nid] = idx;
        open.push(nid, g + heuristic({ c: nc, r: nr }, goalPt));
      }
    }
  }

  console.warn(`[planner] ${m}: no path found (expanded ${expanded} nodes)`);
  return null;
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

function countRisky(gridPath: GridPoint[], grid: NavGrid): number {
  let n = 0;
  for (const p of gridPath) {
    const cell = grid.cells[p.r][p.c];
    if (cell.type === 'deepSnow' || cell.type === 'ice') n++;
  }
  return n;
}

function pathCost(gridPath: GridPoint[], grid: NavGrid): number {
  let cost = 0;
  for (let i = 1; i < gridPath.length; i++) {
    const a = gridPath[i - 1];
    const b = gridPath[i];
    cost += Math.hypot(b.c - a.c, b.r - a.r) * grid.cells[b.r][b.c].cost;
  }
  return cost;
}

function pathLength(path: WorldPoint[]): number {
  let len = 0;
  for (let i = 1; i < path.length; i++) {
    len += Math.hypot(path[i].x - path[i - 1].x, path[i].z - path[i - 1].z);
  }
  return len;
}

/** Debug logging (browser console → enable "Verbose" level to see console.debug). */
function log(p: PlanResult, ms: number): void {
  console.debug(
    `[planner] ${p.mode}: length ${p.length.toFixed(1)} m, cost ${p.cost.toFixed(1)}, ` +
      `risky cells ${p.riskyCrossings}, obstacle cells ${p.obstacleCrossings}, ` +
      `expanded ${p.expanded} nodes, ${ms.toFixed(2)} ms`,
  );
}
