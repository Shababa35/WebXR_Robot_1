import * as THREE from 'three';
import type { LidarScan, Pose2D } from '../sensing/lidar';

const LIDAR_HEIGHT = 0.62;

/** Lidar beams, return points and the robot's estimated pose ("ghost") in the 3D scene. */
export class SensorViz {
  private rays: THREE.LineSegments;
  private hits: THREE.Points;
  private ghost: THREE.Group;
  showRays = true;

  constructor(scene: THREE.Scene, beams: number) {
    const rayGeo = new THREE.BufferGeometry();
    rayGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(beams * 6), 3));
    this.rays = new THREE.LineSegments(
      rayGeo,
      new THREE.LineBasicMaterial({ color: 0xff4d4d, transparent: true, opacity: 0.22, depthWrite: false }),
    );
    this.rays.frustumCulled = false;
    scene.add(this.rays);

    const hitGeo = new THREE.BufferGeometry();
    hitGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(beams * 3), 3));
    this.hits = new THREE.Points(
      hitGeo,
      new THREE.PointsMaterial({ color: 0xff2d2d, size: 0.16, sizeAttenuation: true, depthWrite: false }),
    );
    this.hits.frustumCulled = false;
    scene.add(this.hits);

    // Estimated pose: cyan ring with a heading arrow
    this.ghost = new THREE.Group();
    const ring = new THREE.Mesh(
      new THREE.RingGeometry(0.75, 0.88, 32),
      new THREE.MeshBasicMaterial({ color: 0x22d3ee, transparent: true, opacity: 0.85, side: THREE.DoubleSide }),
    );
    ring.rotation.x = -Math.PI / 2;
    const arrow = new THREE.Mesh(
      new THREE.ConeGeometry(0.16, 0.45, 12),
      new THREE.MeshBasicMaterial({ color: 0x22d3ee }),
    );
    arrow.rotation.x = Math.PI / 2;
    arrow.position.set(0, 0, 1.05);
    this.ghost.add(ring, arrow);
    this.ghost.position.y = 0.08;
    scene.add(this.ghost);
  }

  /** Beams are drawn from the TRUE robot (that's where the sensor physically is). */
  update(truePose: Pose2D, scan: LidarScan | null, est: Pose2D, visible: boolean): void {
    this.rays.visible = visible && this.showRays && !!scan;
    this.hits.visible = visible && !!scan;
    this.ghost.visible = visible;
    this.ghost.position.x = est.x;
    this.ghost.position.z = est.z;
    this.ghost.rotation.y = est.yaw;
    if (!scan) return;

    const rp = this.rays.geometry.attributes.position as THREE.BufferAttribute;
    const hp = this.hits.geometry.attributes.position as THREE.BufferAttribute;
    let nHits = 0;
    for (let i = 0; i < scan.ranges.length; i++) {
      const th = truePose.yaw + scan.angles[i];
      const r = scan.ranges[i];
      const ex = truePose.x + Math.sin(th) * r;
      const ez = truePose.z + Math.cos(th) * r;
      rp.setXYZ(i * 2, truePose.x, LIDAR_HEIGHT, truePose.z);
      rp.setXYZ(i * 2 + 1, ex, LIDAR_HEIGHT, ez);
      if (r < scan.maxRange - 1e-3) hp.setXYZ(nHits++, ex, LIDAR_HEIGHT, ez);
    }
    rp.needsUpdate = true;
    hp.needsUpdate = true;
    this.hits.geometry.setDrawRange(0, nHits);
  }
}
