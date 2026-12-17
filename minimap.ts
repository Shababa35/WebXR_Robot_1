import * as THREE from 'three';
import type { BeliefMap } from '../sensing/beliefMap';
import type { LidarScan, Pose2D } from '../sensing/lidar';
import type { WorldPoint } from '../navigation/planner';

export interface MinimapInfo {
  path: WorldPoint[];
  scan: LidarScan | null;
  est: Pose2D;
  truth: Pose2D;
  odom: Pose2D;
  estError: number;
  odomError: number;
  confident: boolean;
}

/**
 * The robot's own map, drawn top-down: what the planner actually knows.
 * Shown in the desktop HUD and, in VR, on a floating panel (same canvas as a texture).
 */
export class Minimap {
  readonly texture: THREE.CanvasTexture;
  private ctx: CanvasRenderingContext2D;

  constructor(readonly canvas: HTMLCanvasElement) {
    this.ctx = canvas.getContext('2d')!;
    this.texture = new THREE.CanvasTexture(canvas);
  }

  /** A plane showing the minimap, for the XR view. */
  makePanel(size = 0.75): THREE.Mesh {
    const m = new THREE.Mesh(
      new THREE.PlaneGeometry(size, size * (this.canvas.height / this.canvas.width)),
      new THREE.MeshBasicMaterial({ map: this.texture, transparent: true, opacity: 0.95, depthTest: false }),
    );
    m.renderOrder = 10;
    return m;
  }

  draw(map: BeliefMap, info: MinimapInfo): void {
    const { ctx, canvas } = this;
    const g = map.grid;
    const W = canvas.width;
    const mapH = W; // square map area, text strip below
    const s = W / g.cols;
    const toPx = (x: number, z: number): [number, number] => [
      ((x - g.bounds.minX) / (g.bounds.maxX - g.bounds.minX)) * W,
      mapH - ((z - g.bounds.minZ) / (g.bounds.maxZ - g.bounds.minZ)) * mapH,
    ];

    ctx.fillStyle = '#0b1220';
    ctx.fillRect(0, 0, W, canvas.height);

    for (let r = 0; r < g.rows; r++) {
      for (let c = 0; c < g.cols; c++) {
        const cell = g.cells[r][c];
        let color: string;
        if (cell.type === 'obstacle') color = map.isLidarObstacle(c, r) ? '#ef4444' : '#64748b';
        else if (cell.type === 'deepSnow') color = map.isLearned(c, r) ? '#3b82f6' : '#4f7cac';
        else if (cell.type === 'ice') color = map.isLearned(c, r) ? '#22d3ee' : '#7dd3e8';
        else if (map.mode === 'unknown' && !map.isObserved(c, r)) color = '#1e293b';
        else color = '#e2e8f0';
        ctx.fillStyle = color;
        ctx.fillRect(c * s, mapH - (r + 1) * s, Math.ceil(s), Math.ceil(s));
      }
    }

    // Planned path
    if (info.path.length > 1) {
      ctx.strokeStyle = '#16a34a';
      ctx.lineWidth = 2;
      ctx.beginPath();
      info.path.forEach((p, i) => {
        const [px, py] = toPx(p.x, p.z);
        if (i === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      });
      ctx.stroke();
    }

    // Lidar returns, placed where the robot THINKS they are
    if (info.scan) {
      ctx.fillStyle = '#ff2d2d';
      for (let i = 0; i < info.scan.ranges.length; i++) {
        const r = info.scan.ranges[i];
        if (r >= info.scan.maxRange - 1e-3) continue;
        const th = info.est.yaw + info.scan.angles[i];
        const [px, py] = toPx(info.est.x + Math.sin(th) * r, info.est.z + Math.cos(th) * r);
        ctx.fillRect(px - 1, py - 1, 2.5, 2.5);
      }
    }

    // Odometry-only pose (orange X), true pose (white dot), estimate (cyan arrow)
    const [ox, oy] = toPx(info.odom.x, info.odom.z);
    ctx.strokeStyle = '#f97316';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(ox - 4, oy - 4);
    ctx.lineTo(ox + 4, oy + 4);
    ctx.moveTo(ox + 4, oy - 4);
    ctx.lineTo(ox - 4, oy + 4);
    ctx.stroke();

    const [tx, ty] = toPx(info.truth.x, info.truth.z);
    ctx.fillStyle = '#ffffff';
    ctx.beginPath();
    ctx.arc(tx, ty, 4, 0, Math.PI * 2);
    ctx.fill();

    const [ex, ey] = toPx(info.est.x, info.est.z);
    const hx = Math.sin(info.est.yaw);
    const hy = -Math.cos(info.est.yaw);
    ctx.strokeStyle = '#22d3ee';
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.arc(ex, ey, 6, 0, Math.PI * 2);
    ctx.moveTo(ex, ey);
    ctx.lineTo(ex + hx * 12, ey + hy * 12);
    ctx.stroke();

    // Text strip
    ctx.fillStyle = '#e2e8f0';
    ctx.font = '12px sans-serif';
    ctx.textBaseline = 'top';
    ctx.fillText(
      `${map.mode === 'known' ? 'Known' : 'Unknown'} map · lidar error ${info.estError.toFixed(2)} m · odometry ${info.odomError.toFixed(1)} m`,
      6,
      mapH + 5,
    );
    ctx.fillStyle = info.confident ? '#6ee7a8' : '#fcd34d';
    ctx.fillText(info.confident ? 'Localized — mapping' : 'Uncertain — mapping paused', 6, mapH + 21);

    this.texture.needsUpdate = true;
  }
}
