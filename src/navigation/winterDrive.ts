import { NavGrid } from './grid';

export const BASE_SPEED = 2.4;
export const BASE_TURN = 1.8;

export interface DriveLimits {
  maxSpeed: number;
  maxTurn: number;
  cellSlip: number;
  zoneType: string;
}

export function winterDriveLimits(grid: NavGrid, x: number, z: number): DriveLimits {
  const cell = grid.cellAtWorld(x, z);
  let speedMul = 1;
  let turnMul = 1;

  switch (cell.type) {
    case 'ice':
      speedMul = 0.45;
      turnMul = 0.4;
      break;
    case 'deepSnow':
      speedMul = 0.35;
      turnMul = 0.55;
      break;
    case 'obstacle':
      speedMul = 0;
      turnMul = 0.2;
      break;
    default:
      speedMul = 1;
      turnMul = 1;
  }

  // Extra caution near snow banks / obstacles
  const nearBank = isNearType(grid, x, z, 'obstacle', 2.5) || isNearType(grid, x, z, 'deepSnow', 1.5);
  if (nearBank && cell.type === 'clear') {
    speedMul *= 0.7;
    turnMul *= 0.75;
  }

  return {
    maxSpeed: BASE_SPEED * speedMul,
    maxTurn: BASE_TURN * turnMul,
    cellSlip: cell.slip,
    zoneType: cell.type,
  };
}

function isNearType(
  grid: NavGrid,
  x: number,
  z: number,
  type: string,
  radius: number,
): boolean {
  const steps = 8;
  for (let i = 0; i < steps; i++) {
    const a = (i / steps) * Math.PI * 2;
    const sx = x + Math.cos(a) * radius;
    const sz = z + Math.sin(a) * radius;
    if (grid.cellAtWorld(sx, sz).type === type) return true;
  }
  return false;
}
