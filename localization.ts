import { gaussian, type LidarScan, type Pose2D } from './lidar';
import type { BeliefMap } from './beliefMap';

/**
 * Pose estimation = wheel odometry + lidar scan matching.
 *
 * Odometry integrates what the wheel encoders report. In snow the wheels spin, so the
 * encoders say the robot moved when it didn't: pure odometry drifts quickly.
 *
 * Every lidar scan is matched against the robot's map (correlative scan matching, the
 * idea behind slam_toolbox / Karto in ROS 2): candidate poses around the odometry
 * prediction are scored by how well the scan end points line up with occupied cells,
 * and the best one becomes the new estimate. In "unknown map" mode the map being matched
 * against is the one the robot is building itself, so this is a simple form of SLAM.
 *
 * `odom` is kept separately (never corrected) to show how far odometry alone would drift.
 */
export class PoseEstimator {
  est: Pose2D = { x: 0, z: 0, yaw: 0 };
  odom: Pose2D = { x: 0, z: 0, yaw: 0 };
  /** Wheel-encoder scale error and gyro bias, re-drawn on every reset */
  private wheelScale = 1;
  private gyroBias = 0;
  lastMatchScore = 0;
  /**
   * Rough position uncertainty in metres. Grows with every metre of wheel odometry
   * (more when turning) and drops back after a good scan match. While it is high,
   * new scans are NOT added to the map, so a lost robot doesn't corrupt its own map.
   */
  uncertainty = 0;
  lastMatchPoints = 0;
  corrections = 0;

  reset(pose: Pose2D): void {
    this.est = { ...pose };
    this.odom = { ...pose };
    this.wheelScale = 1 + 0.03 * gaussian();
    this.gyroBias = 0.01 * gaussian();
    this.uncertainty = 0;
  }

  /** Move the estimate without odometry (robot was placed somewhere, e.g. a demo reset). */
  teleport(pose: Pose2D): void {
    this.est = { ...pose };
    this.odom = { ...pose };
    this.uncertainty = 0;
  }

  /** Confident enough to add scans to the map. */
  get confident(): boolean {
    return this.uncertainty < 0.3;
  }

  /**
   * Dead-reckoning step.
   * @param wheelSpeed speed the wheel encoders report (= commanded speed, also while spinning)
   * @param yawRate turn rate measured by the gyro
   */
  predict(wheelSpeed: number, yawRate: number, dt: number): void {
    const measuredYaw = (yawRate + this.gyroBias) * dt + gaussian() * 0.002;
    const dist = wheelSpeed * this.wheelScale * dt * (1 + 0.02 * gaussian());
    this.uncertainty += Math.abs(dist) * 0.05 + Math.abs(measuredYaw) * 0.1;
    for (const p of [this.est, this.odom]) {
      p.yaw += measuredYaw;
      p.x += Math.sin(p.yaw) * dist;
      p.z += Math.cos(p.yaw) * dist;
    }
  }

  /** Correct the estimate by matching the scan against the map. Returns true if applied. */
  correct(scan: LidarScan, map: BeliefMap): boolean {
    // Robot-frame end points of real returns (every 2nd beam is enough)
    const pts: { a: number; r: number }[] = [];
    for (let i = 0; i < scan.ranges.length; i += 2) {
      const r = scan.ranges[i];
      if (r < scan.maxRange - 1e-3 && r > 0.3) pts.push({ a: scan.angles[i], r });
    }
    this.lastMatchPoints = pts.length;
    if (pts.length < 8) return false;

    const base = this.est;
    const prior = (dx: number, dz: number, dyaw: number) =>
      pts.length * 0.04 * ((dx * dx + dz * dz) / 0.25 + (dyaw * dyaw) / 0.01);
    const score = (dx: number, dz: number, dyaw: number) => {
      const x = base.x + dx;
      const z = base.z + dz;
      const yaw = base.yaw + dyaw;
      let s = 0;
      for (const p of pts) {
        const th = yaw + p.a;
        s += likelihood(map, x + Math.sin(th) * p.r, z + Math.cos(th) * p.r);
      }
      return s - prior(dx, dz, dyaw);
    };

    // Coarse grid search, then a finer one around the best candidate
    let best = { dx: 0, dz: 0, dyaw: 0, s: score(0, 0, 0) };
    const zero = best.s;
    const search = (cx: number, cz: number, cy: number, step: number, n: number, ystep: number, ny: number) => {
      for (let iy = -ny; iy <= ny; iy++) {
        for (let ix = -n; ix <= n; ix++) {
          for (let iz = -n; iz <= n; iz++) {
            const dx = cx + ix * step;
            const dz = cz + iz * step;
            const dyaw = cy + iy * ystep;
            const s = score(dx, dz, dyaw);
            if (s > best.s) best = { dx, dz, dyaw, s };
          }
        }
      }
    };
    search(0, 0, 0, 0.15, 4, 0.04, 2);
    search(best.dx, best.dz, best.dyaw, 0.05, 2, 0.01, 2);

    this.lastMatchScore = best.s / pts.length;
    // Only accept a clear improvement backed by enough matching returns
    if (best.s <= zero || this.lastMatchScore < 0.3) return false;
    this.est = { x: base.x + best.dx, z: base.z + best.dz, yaw: base.yaw + best.dyaw };
    this.corrections++;
    if (this.lastMatchScore >= 0.7) this.uncertainty = Math.min(this.uncertainty, 0.05);
    return true;
  }
}

const SIGMA = 0.12;

/** Squared distance from a point to a grid cell's square (0 if inside). */
function distSqToCell(map: BeliefMap, c: number, r: number, x: number, z: number): number {
  const g = map.grid;
  const minX = g.bounds.minX + c * g.cellSize;
  const minZ = g.bounds.minZ + r * g.cellSize;
  const ex = Math.max(minX - x, 0, x - (minX + g.cellSize));
  const ez = Math.max(minZ - z, 0, z - (minZ + g.cellSize));
  return ex * ex + ez * ez;
}

/**
 * How well a world point lines up with an obstacle SURFACE (1 = exactly on it).
 * Outside obstacles: distance to the nearest occupied cell. Inside an obstacle:
 * distance to the nearest free cell, so a point buried deep in a wall scores low too.
 */
function likelihood(map: BeliefMap, x: number, z: number): number {
  const g = map.grid;
  const c0 = g.worldToCol(x);
  const r0 = g.worldToRow(z);
  const inside = map.isOccupied(c0, r0);
  let best = Infinity;
  for (let dr = -1; dr <= 1; dr++) {
    for (let dc = -1; dc <= 1; dc++) {
      if (!dr && !dc) continue;
      const c = c0 + dc;
      const r = r0 + dr;
      // Outside: look for walls. Inside: look for the free space next to the wall.
      if (map.isOccupied(c, r) !== !inside) continue;
      const d = distSqToCell(map, c, r, x, z);
      if (d < best) best = d;
    }
  }
  if (inside && best === Infinity) best = 1; // deep inside a thick wall
  return best === Infinity ? 0 : Math.exp(-best / (2 * SIGMA * SIGMA));
}
