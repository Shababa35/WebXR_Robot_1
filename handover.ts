import { NavGrid } from '../navigation/grid';
import type { RobotMode } from '../recovery/stateMachine';

export interface HandoverCheck {
  allowed: boolean;
  reason: string;
}

/**
 * Blocks handover while robot is still stuck or sitting in deep snow.
 */
export function canHandover(
  mode: RobotMode,
  grid: NavGrid,
  x: number,
  z: number,
  currentlyStuck: boolean,
): HandoverCheck {
  if (mode !== 'manual') {
    return { allowed: false, reason: 'Handover only available during manual takeover.' };
  }
  if (currentlyStuck) {
    return { allowed: false, reason: 'Blocked: robot still stuck (wheels slipping).' };
  }
  if (!grid.isSafeForHandover(x, z)) {
    return {
      allowed: false,
      reason: 'Blocked: move fully onto clear ground (leave deep snow) before handover.',
    };
  }
  return { allowed: true, reason: 'Clear ground — handover OK.' };
}
