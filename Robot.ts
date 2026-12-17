import * as THREE from 'three';

export interface RobotPose {
  x: number;
  z: number;
  yaw: number;
}

export class Robot {
  readonly group: THREE.Group;
  readonly helpBeacon: THREE.Mesh;
  readonly helpLight: THREE.PointLight;
  yaw = 0;
  commandedSpeed = 0;
  actualSpeed = 0;
  wheelSpin = 0;

  private wheels: THREE.Mesh[] = [];
  private statusLight: THREE.Mesh;
  private slipParticles: THREE.Points;
  private slipLife = 0;

  constructor() {
    this.group = new THREE.Group();
    this.group.name = 'deliveryRobot';

    const bodyMat = new THREE.MeshStandardMaterial({
      color: 0x1e3a5f,
      metalness: 0.4,
      roughness: 0.4,
    });
    const accentMat = new THREE.MeshStandardMaterial({
      color: 0xea580c,
      metalness: 0.25,
      roughness: 0.45,
    });
    const wheelMat = new THREE.MeshStandardMaterial({
      color: 0x0f172a,
      roughness: 0.85,
    });
    const trimMat = new THREE.MeshStandardMaterial({
      color: 0xcbd5e1,
      metalness: 0.55,
      roughness: 0.35,
    });

    const body = new THREE.Mesh(new THREE.BoxGeometry(1.2, 0.55, 1.65), bodyMat);
    body.position.y = 0.45;
    body.castShadow = true;
    body.receiveShadow = true;
    this.group.add(body);

    const bumper = new THREE.Mesh(new THREE.BoxGeometry(1.15, 0.16, 0.18), trimMat);
    bumper.position.set(0, 0.32, 0.78);
    this.group.add(bumper);

    const cabin = new THREE.Mesh(new THREE.BoxGeometry(0.88, 0.38, 0.72), accentMat);
    cabin.position.set(0, 0.86, -0.18);
    cabin.castShadow = true;
    this.group.add(cabin);

    const lid = new THREE.Mesh(new THREE.BoxGeometry(0.98, 0.08, 1.05), bodyMat);
    lid.position.set(0, 0.76, 0.18);
    this.group.add(lid);

    const logo = new THREE.Mesh(
      new THREE.BoxGeometry(0.35, 0.02, 0.35),
      new THREE.MeshStandardMaterial({ color: 0xf8fafc, roughness: 0.6 }),
    );
    logo.position.set(0, 0.81, 0.2);
    this.group.add(logo);

    for (const side of [-1, 1]) {
      const light = new THREE.Mesh(
        new THREE.SphereGeometry(0.06, 10, 10),
        new THREE.MeshStandardMaterial({
          color: 0xfef3c7,
          emissive: 0xfbbf24,
          emissiveIntensity: 1.4,
        }),
      );
      light.position.set(side * 0.38, 0.38, 0.86);
      this.group.add(light);
    }

    const wheelGeo = new THREE.CylinderGeometry(0.23, 0.23, 0.2, 18);
    const offsets: [number, number, number][] = [
      [-0.58, 0.23, 0.52],
      [0.58, 0.23, 0.52],
      [-0.58, 0.23, -0.52],
      [0.58, 0.23, -0.52],
    ];
    for (const [x, y, z] of offsets) {
      const w = new THREE.Mesh(wheelGeo, wheelMat);
      w.rotation.z = Math.PI / 2;
      w.position.set(x, y, z);
      w.castShadow = true;
      this.group.add(w);
      this.wheels.push(w);
    }

    this.statusLight = new THREE.Mesh(
      new THREE.SphereGeometry(0.09, 14, 14),
      new THREE.MeshStandardMaterial({
        color: 0x22c55e,
        emissive: 0x166534,
        emissiveIntensity: 1.4,
      }),
    );
    this.statusLight.position.set(0, 1.08, -0.42);
    this.group.add(this.statusLight);

    this.helpBeacon = new THREE.Mesh(
      new THREE.ConeGeometry(0.2, 0.55, 14),
      new THREE.MeshStandardMaterial({
        color: 0xef4444,
        emissive: 0xb91c1c,
        emissiveIntensity: 2,
        transparent: true,
        opacity: 0,
      }),
    );
    this.helpBeacon.position.set(0, 1.5, 0);
    this.group.add(this.helpBeacon);

    this.helpLight = new THREE.PointLight(0xef4444, 0, 8);
    this.helpLight.position.set(0, 1.6, 0);
    this.group.add(this.helpLight);

    const slipCount = 40;
    const slipPos = new Float32Array(slipCount * 3);
    const slipGeo = new THREE.BufferGeometry();
    slipGeo.setAttribute('position', new THREE.BufferAttribute(slipPos, 3));
    this.slipParticles = new THREE.Points(
      slipGeo,
      new THREE.PointsMaterial({
        color: 0xe2e8f0,
        size: 0.07,
        transparent: true,
        opacity: 0,
        depthWrite: false,
      }),
    );
    this.group.add(this.slipParticles);
  }

  get position(): THREE.Vector3 {
    return this.group.position;
  }

  getPose(): RobotPose {
    return { x: this.group.position.x, z: this.group.position.z, yaw: this.yaw };
  }

  setPose(x: number, z: number, yaw: number): void {
    this.group.position.set(x, 0, z);
    this.yaw = yaw;
    this.group.rotation.y = yaw;
  }

  setStatusColor(hex: number, emissive = hex): void {
    const mat = this.statusLight.material as THREE.MeshStandardMaterial;
    mat.color.setHex(hex);
    mat.emissive.setHex(emissive);
  }

  setHelpVisible(on: boolean): void {
    const mat = this.helpBeacon.material as THREE.MeshStandardMaterial;
    mat.opacity = on ? 0.95 : 0;
    mat.emissiveIntensity = on ? 2.5 : 0;
    this.helpLight.intensity = on ? 2.2 : 0;
  }

  drive(forwardCmd: number, yawRate: number, slip: number, dt: number): number {
    this.commandedSpeed = forwardCmd;
    const traction = Math.max(0, 1 - slip);
    const actualForward = forwardCmd * traction;
    this.actualSpeed = actualForward;
    this.wheelSpin += Math.abs(forwardCmd) * dt * (2.5 + slip * 4);

    this.yaw += yawRate * dt;
    this.group.rotation.y = this.yaw;

    const dx = Math.sin(this.yaw) * actualForward * dt;
    const dz = Math.cos(this.yaw) * actualForward * dt;
    this.group.position.x += dx;
    this.group.position.z += dz;

    // Subtle body bob when driving
    this.group.position.y = Math.abs(actualForward) > 0.05 ? Math.sin(this.wheelSpin * 2) * 0.015 : 0;

    for (const w of this.wheels) {
      w.rotation.x = this.wheelSpin;
    }

    if (slip > 0.55 && Math.abs(forwardCmd) > 0.4) {
      this.slipLife = Math.min(1, this.slipLife + dt * 3);
    } else {
      this.slipLife = Math.max(0, this.slipLife - dt * 2);
    }
    this.updateSlipVisual(dt);

    return Math.hypot(dx, dz);
  }

  private updateSlipVisual(dt: number): void {
    const mat = this.slipParticles.material as THREE.PointsMaterial;
    mat.opacity = this.slipLife * 0.7;
    if (this.slipLife <= 0) return;

    const pos = this.slipParticles.geometry.attributes.position as THREE.BufferAttribute;
    for (let i = 0; i < pos.count; i++) {
      let x = pos.getX(i) + (Math.random() - 0.5) * dt * 1.5;
      let y = pos.getY(i) + dt * (0.4 + Math.random());
      let z = pos.getZ(i) - dt * (0.5 + Math.random());
      if (y > 0.9 || Math.random() < dt * 2) {
        x = (Math.random() - 0.5) * 0.8;
        y = 0.1 + Math.random() * 0.15;
        z = -0.2 + (Math.random() - 0.5) * 0.4;
      }
      pos.setXYZ(i, x, y, z);
    }
    pos.needsUpdate = true;
  }

  updateHelpPulse(t: number): void {
    const mat = this.helpBeacon.material as THREE.MeshStandardMaterial;
    if (mat.opacity > 0) {
      const pulse = 1.5 + Math.sin(t * 8) * 1.2;
      mat.emissiveIntensity = pulse;
      this.helpLight.intensity = 1.4 + Math.sin(t * 8) * 1.1;
      this.helpBeacon.position.y = 1.5 + Math.sin(t * 4) * 0.06;
      this.helpBeacon.rotation.y = t * 2;
    }
  }
}
