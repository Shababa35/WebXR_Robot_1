import * as THREE from 'three';
import { Robot } from '../robot/Robot';
import { NavGrid, type GridCell } from '../navigation/grid';

export type Level = 1 | 2 | 3 | 4; // light snow, medium snow + trash, heavy snow, brick

const Z = -18; // a clear lane on the map
const HIT = -1.2; // x where the robot gets stuck
const HEADING = Math.PI / 2; // facing +x

export class ObstacleDemo {
  active = false;
  private level: Level = 1;
  private t = 0;
  private props = new THREE.Group();
  private saved: [number, number, GridCell][] = [];

  constructor(scene: THREE.Scene, private robot: Robot, private grid: NavGrid) {
    scene.add(this.props);
    robot.group.rotation.order = 'YXZ';
  }

  start(level: Level): void {
    this.clear();
    this.level = level;
    this.t = 0;
    this.active = true;
    this.robot.setPose(-5, Z, HEADING);

    const add = (w: number, h: number, d: number, color: number, x: number, y: number, z: number, round = false) => {
      const geo = round ? new THREE.SphereGeometry(0.5, 20, 12) : new THREE.BoxGeometry(1, 1, 1);
      const m = new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ color, roughness: 0.9 }));
      m.scale.set(w, h, d);
      m.position.set(x, y, Z + z);
      m.castShadow = true;
      this.props.add(m);
    };
    if (level < 4) add(1.4 + level * 0.3, level * 0.25, 2 + level * 0.3, 0xbfdbfe, 0, 0, 0, true);
    if (level === 2) {
      add(0.3, 0.25, 0.35, 0x166534, -0.3, 0.2, 0.5);
      add(0.35, 0.2, 0.25, 0x713f12, -0.2, 0.2, -0.4);
    }
    if (level === 4) {
      for (const z of [-0.45, 0, 0.45]) add(0.35, 0.35, 0.42, 0xb91c1c, 0, 0.18, z);
      // Block these cells so the planner and manual driving go around the brick
      const c = this.grid.worldToCol(0);
      const r = this.grid.worldToRow(Z);
      this.saved.push([r, c, this.grid.cells[r][c]]);
      this.grid.cells[r][c] = { type: 'obstacle', cost: Infinity, slip: 1 };
    }
  }

  /** Stop animating and level the robot. The obstacle stays in the world. */
  stop(): void {
    if (!this.active) return;
    this.active = false;
    const g = this.robot.group;
    g.rotation.x = g.rotation.z = 0;
    g.position.y = 0;
  }

  clear(): void {
    this.stop();
    this.props.clear();
    for (const [r, c, cell] of this.saved) this.grid.cells[r][c] = cell;
    this.saved = [];
  }

  update(dt: number): { label: string; result?: 'passed' | 'help' } {
    this.t += dt;
    const approach = 1.6;
    const pause = 0.8;
    const exit = 2.2;
    const work = [0, 3, 3.5, 5, 9][this.level];
    const u = this.t - approach - pause;

    let x = HIT;
    let y = 0;
    let pitch = 0; // positive = front up
    let roll = 0;
    let yaw = HEADING;
    let wheels = 2;
    let label = 'Stuck! Wheels spinning';
    let result: 'passed' | 'help' | undefined;

    const wiggle = (s: number) => {
      yaw += Math.sin(s * 10) * 0.35;
      roll = Math.sin(s * 10) * 0.09;
      label = 'Maneuver 1: wiggle';
    };
    const lift = (s: number) => {
      const p = (s % 3.5) / 3.5;
      if (p < 0.3) {
        x = HIT - (p / 0.3) * 0.6;
        wheels = -2;
      } else {
        const q = (p - 0.3) / 0.7;
        x = HIT - 0.6 + q * 0.6;
        pitch = Math.sin(q * Math.PI) * 0.45;
      }
      label = 'Maneuver 2: back up, lift the front';
    };
    const dig = (s: number) => {
      x = HIT - 0.25 + Math.sin(s * 5) * 0.55;
      y = -0.1;
      pitch = Math.max(0, Math.sin(s * 5)) * 0.4;
      yaw += Math.sin(s * 9) * 0.2;
      wheels = Math.cos(s * 5) >= 0 ? 2.5 : -2.5;
      label = 'Maneuver 3: rock hard and dig out';
    };

    if (this.t < approach) {
      x = -5 + (this.t / approach) * (HIT + 5);
      label = 'Driving towards obstacle';
    } else if (u >= 0 && u < work) {
      if (this.level === 1) wiggle(u);
      else if (this.level === 2) lift(u);
      else if (this.level === 3) dig(u);
      else if (u < 2.5) wiggle(u);
      else if (u < 6) lift(u - 2.5);
      else dig(u - 6);
    } else if (u >= work) {
      if (this.level === 4) {
        wheels = 0;
        label = 'Truly stuck: take over (Space / XR trigger)';
        result = 'help';
      } else {
        const q = Math.min(1, (u - work) / exit);
        x = HIT + q * (3.5 - HIT);
        y = Math.max(0, 1 - Math.abs(x) / 1.5) * this.level * 0.09;
        label = 'Freed! Driving on';
        if (q >= 1) result = 'passed';
      }
    }

    // slip = 1 spins the wheels and throws snow; the position is scripted below
    this.robot.drive(wheels, 0, 1, dt);
    this.robot.yaw = yaw;
    const g = this.robot.group;
    g.position.set(x, y + Math.sin(pitch) * 0.55, Z);
    g.rotation.set(-pitch, yaw, roll);
    if (result) this.stop();
    return { label, result };
  }
}
