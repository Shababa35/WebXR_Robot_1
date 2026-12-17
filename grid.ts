export type ZoneType = 'clear' | 'ice' | 'deepSnow' | 'obstacle';

export interface GridCell {
  type: ZoneType;
  /** Path planning cost multiplier */
  cost: number;
  /** 0 = full traction, 1 = no traction */
  slip: number;
}

export interface WorldBounds {
  minX: number;
  maxX: number;
  minZ: number;
  maxZ: number;
}

export interface ZoneRect {
  minX: number;
  maxX: number;
  minZ: number;
  maxZ: number;
  type: Exclude<ZoneType, 'clear'>;
}

export const WORLD: WorldBounds = {
  minX: -25,
  maxX: 25,
  minZ: -25,
  maxZ: 25,
};

export const CELL_SIZE = 1;

export const DEFAULT_ZONES: ZoneRect[] = [
  { minX: -6, maxX: 2, minZ: -4, maxZ: 4, type: 'deepSnow' },
  { minX: 4, maxX: 12, minZ: -14, maxZ: -6, type: 'deepSnow' },
  { minX: -14, maxX: -6, minZ: 6, maxZ: 14, type: 'ice' },
  { minX: 6, maxX: 14, minZ: 4, maxZ: 10, type: 'ice' },
  { minX: -2, maxX: 2, minZ: 10, maxZ: 16, type: 'deepSnow' },
  // Soft obstacles / snow banks along edges of a corridor
  { minX: -18, maxX: -16, minZ: -10, maxZ: 10, type: 'obstacle' },
  { minX: 16, maxX: 18, minZ: -8, maxZ: 8, type: 'obstacle' },
  // Walls placed across the straight START → GOAL line, so the planner has to go around them
  { minX: -11, maxX: -8, minZ: -13, maxZ: -5, type: 'obstacle' },
  { minX: 3, maxX: 5, minZ: -3, maxZ: 8, type: 'obstacle' },
];

const ZONE_COST: Record<ZoneType, number> = {
  clear: 1,
  ice: 4,
  deepSnow: 12,
  obstacle: Infinity,
};

const ZONE_SLIP: Record<ZoneType, number> = {
  clear: 0.05,
  ice: 0.45,
  deepSnow: 0.75,
  obstacle: 1,
};

export class NavGrid {
  readonly cols: number;
  readonly rows: number;
  readonly cells: GridCell[][];

  constructor(
    readonly bounds: WorldBounds = WORLD,
    readonly cellSize: number = CELL_SIZE,
    zones: ZoneRect[] = DEFAULT_ZONES,
  ) {
    this.cols = Math.round((bounds.maxX - bounds.minX) / cellSize);
    this.rows = Math.round((bounds.maxZ - bounds.minZ) / cellSize);
    this.cells = [];

    for (let r = 0; r < this.rows; r++) {
      const row: GridCell[] = [];
      for (let c = 0; c < this.cols; c++) {
        row.push({ type: 'clear', cost: ZONE_COST.clear, slip: ZONE_SLIP.clear });
      }
      this.cells.push(row);
    }

    for (const zone of zones) {
      this.paintZone(zone);
    }
  }

  paintZone(zone: ZoneRect): void {
    const c0 = this.worldToCol(zone.minX);
    const c1 = this.worldToCol(zone.maxX);
    const r0 = this.worldToRow(zone.minZ);
    const r1 = this.worldToRow(zone.maxZ);
    for (let r = Math.max(0, r0); r <= Math.min(this.rows - 1, r1); r++) {
      for (let c = Math.max(0, c0); c <= Math.min(this.cols - 1, c1); c++) {
        this.cells[r][c] = {
          type: zone.type,
          cost: ZONE_COST[zone.type],
          slip: ZONE_SLIP[zone.type],
        };
      }
    }
  }

  worldToCol(x: number): number {
    return Math.floor((x - this.bounds.minX) / this.cellSize);
  }

  worldToRow(z: number): number {
    return Math.floor((z - this.bounds.minZ) / this.cellSize);
  }

  colToWorld(c: number): number {
    return this.bounds.minX + (c + 0.5) * this.cellSize;
  }

  rowToWorld(r: number): number {
    return this.bounds.minZ + (r + 0.5) * this.cellSize;
  }

  inBounds(c: number, r: number): boolean {
    return c >= 0 && r >= 0 && c < this.cols && r < this.rows;
  }

  cellAtWorld(x: number, z: number): GridCell {
    const c = this.worldToCol(x);
    const r = this.worldToRow(z);
    if (!this.inBounds(c, r)) {
      return { type: 'obstacle', cost: Infinity, slip: 1 };
    }
    return this.cells[r][c];
  }

  isClearGround(x: number, z: number): boolean {
    const cell = this.cellAtWorld(x, z);
    return cell.type === 'clear' || cell.type === 'ice';
  }

  /** Higher slip zones (deep snow) block safe handover. */
  isHighRisk(x: number, z: number): boolean {
    const cell = this.cellAtWorld(x, z);
    return cell.type === 'deepSnow' || cell.type === 'obstacle';
  }

  /** True when robot is safely outside deep snow / obstacles (with small margin). */
  isSafeForHandover(x: number, z: number): boolean {
    if (this.isHighRisk(x, z)) return false;
    const margin = 0.6;
    for (const dx of [-margin, 0, margin]) {
      for (const dz of [-margin, 0, margin]) {
        if (this.isHighRisk(x + dx, z + dz)) return false;
      }
    }
    return this.isClearGround(x, z);
  }
}
