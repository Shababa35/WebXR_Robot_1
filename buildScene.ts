import * as THREE from 'three';
import { DEFAULT_ZONES, WORLD, ZoneRect } from '../navigation/grid';
import type { PlanMode, WorldPoint } from '../navigation/planner';

export interface SceneBundle {
  scene: THREE.Scene;
  pathMesh: THREE.Mesh;
  startMarker: THREE.Group;
  goalMarker: THREE.Group;
  snow: THREE.Points;
  zones: ZoneRect[];
}

const ZONE_COLORS: Record<string, number> = {
  deepSnow: 0x4f7cac,
  ice: 0x7dd3e8,
  obstacle: 0x5c6b7a,
};

export function buildScene(): SceneBundle {
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x6d8499);
  scene.fog = new THREE.FogExp2(0x8aa0b4, 0.016);

  const hemi = new THREE.HemisphereLight(0xe8f1f8, 0x6b7c8c, 0.85);
  scene.add(hemi);

  const sun = new THREE.DirectionalLight(0xfff1d6, 1.35);
  sun.position.set(22, 32, 14);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  sun.shadow.camera.near = 1;
  sun.shadow.camera.far = 90;
  sun.shadow.camera.left = -32;
  sun.shadow.camera.right = 32;
  sun.shadow.camera.top = 32;
  sun.shadow.camera.bottom = -32;
  sun.shadow.bias = -0.0002;
  scene.add(sun);

  const fill = new THREE.DirectionalLight(0xb8d4e8, 0.35);
  fill.position.set(-16, 12, -10);
  scene.add(fill);

  const groundSize = WORLD.maxX - WORLD.minX;
  const ground = new THREE.Mesh(
    new THREE.PlaneGeometry(groundSize, groundSize, 64, 64),
    new THREE.MeshStandardMaterial({
      color: 0xf4f7fb,
      roughness: 0.92,
      metalness: 0.02,
    }),
  );
  ground.rotation.x = -Math.PI / 2;
  ground.receiveShadow = true;
  scene.add(ground);

  const pos = ground.geometry.attributes.position;
  for (let i = 0; i < pos.count; i++) {
    const x = pos.getX(i);
    const y = pos.getY(i);
    pos.setZ(i, Math.sin(x * 0.28) * 0.05 + Math.cos(y * 0.33) * 0.04 + Math.sin((x + y) * 0.15) * 0.03);
  }
  ground.geometry.computeVertexNormals();

  // Soft outer snow banks
  const bankRing = new THREE.Mesh(
    new THREE.RingGeometry(22, 26, 64),
    new THREE.MeshStandardMaterial({
      color: 0xdfe7ef,
      roughness: 1,
      side: THREE.DoubleSide,
    }),
  );
  bankRing.rotation.x = -Math.PI / 2;
  bankRing.position.y = 0.03;
  scene.add(bankRing);

  const zones = DEFAULT_ZONES;
  for (const zone of zones) {
    addZoneMesh(scene, zone);
  }

  addClearedCorridor(scene, -10, 0, 4, 34, 0);
  addClearedCorridor(scene, 10, 2, 4, 30, 0.12);

  for (let i = 0; i < 26; i++) {
    const tree = makeTree(0.75 + (i % 5) * 0.12);
    const angle = (i / 26) * Math.PI * 2 + (i % 3) * 0.08;
    const radius = 21 + (i % 4) * 1.4;
    tree.position.set(Math.cos(angle) * radius, 0, Math.sin(angle) * radius);
    scene.add(tree);
  }

  // Visible path ribbon (tube updated later)
  const pathMesh = new THREE.Mesh(
    new THREE.TubeGeometry(new THREE.LineCurve3(new THREE.Vector3(), new THREE.Vector3(0.01, 0, 0)), 2, 0.12, 6, false),
    new THREE.MeshStandardMaterial({
      color: 0x16a34a,
      emissive: 0x14532d,
      emissiveIntensity: 0.45,
      roughness: 0.4,
      metalness: 0.1,
    }),
  );
  pathMesh.visible = false;
  pathMesh.castShadow = false;
  scene.add(pathMesh);

  const startMarker = makeFlag(0x22c55e, 'START');
  startMarker.position.set(-18, 0, -18);
  scene.add(startMarker);

  const goalMarker = makeFlag(0xf59e0b, 'GOAL');
  goalMarker.position.set(18, 0, 18);
  scene.add(goalMarker);

  const snow = createSnowfall();
  scene.add(snow);

  return { scene, pathMesh, startMarker, goalMarker, snow, zones };
}

function addClearedCorridor(
  scene: THREE.Scene,
  x: number,
  z: number,
  w: number,
  len: number,
  rot: number,
): void {
  const corridor = new THREE.Mesh(
    new THREE.PlaneGeometry(w, len),
    new THREE.MeshStandardMaterial({
      color: 0xe8eef5,
      roughness: 1,
      transparent: true,
      opacity: 0.7,
    }),
  );
  corridor.rotation.x = -Math.PI / 2;
  corridor.rotation.z = rot;
  corridor.position.set(x, 0.025, z);
  scene.add(corridor);

  // Tire groove hints
  for (const ox of [-0.7, 0.7]) {
    const groove = new THREE.Mesh(
      new THREE.PlaneGeometry(0.12, len * 0.92),
      new THREE.MeshStandardMaterial({
        color: 0xc5ced8,
        roughness: 1,
        transparent: true,
        opacity: 0.55,
      }),
    );
    groove.rotation.x = -Math.PI / 2;
    groove.rotation.z = rot;
    const ca = Math.cos(rot);
    const sa = Math.sin(rot);
    groove.position.set(x + ox * ca, 0.03, z + ox * sa);
    scene.add(groove);
  }
}

function addZoneMesh(scene: THREE.Scene, zone: ZoneRect): void {
  const w = zone.maxX - zone.minX;
  const d = zone.maxZ - zone.minZ;
  const color = ZONE_COLORS[zone.type] ?? 0xffffff;
  const cx = (zone.minX + zone.maxX) / 2;
  const cz = (zone.minZ + zone.maxZ) / 2;

  const mesh = new THREE.Mesh(
    new THREE.PlaneGeometry(w, d),
    new THREE.MeshStandardMaterial({
      color,
      transparent: true,
      opacity: zone.type === 'obstacle' ? 0.62 : 0.42,
      roughness: zone.type === 'ice' ? 0.25 : 0.85,
      metalness: zone.type === 'ice' ? 0.35 : 0.05,
      depthWrite: false,
    }),
  );
  mesh.rotation.x = -Math.PI / 2;
  mesh.position.set(cx, 0.04, cz);
  mesh.receiveShadow = true;
  scene.add(mesh);

  // Outline ring for readability
  const edge = new THREE.Mesh(
    new THREE.PlaneGeometry(w + 0.25, d + 0.25),
    new THREE.MeshBasicMaterial({
      color: zone.type === 'deepSnow' ? 0x2563eb : zone.type === 'ice' ? 0x22d3ee : 0x94a3b8,
      transparent: true,
      opacity: 0.22,
      depthWrite: false,
    }),
  );
  edge.rotation.x = -Math.PI / 2;
  edge.position.set(cx, 0.035, cz);
  scene.add(edge);

  if (zone.type === 'obstacle') {
    // Solid snow bank so obstacles are clearly visible as something to drive around
    const bank = new THREE.Mesh(
      new THREE.BoxGeometry(w, 0.9, d),
      new THREE.MeshStandardMaterial({ color: 0xdde6ef, roughness: 0.95 }),
    );
    bank.position.set(cx, 0.45, cz);
    bank.castShadow = true;
    bank.receiveShadow = true;
    scene.add(bank);
  }

  if (zone.type === 'deepSnow') {
    const count = 3;
    for (let i = 0; i < count; i++) {
      const mound = new THREE.Mesh(
        new THREE.SphereGeometry(Math.min(w, d) * (0.18 + i * 0.04), 14, 10),
        new THREE.MeshStandardMaterial({ color: 0xf8fbff, roughness: 0.96 }),
      );
      mound.scale.y = 0.28 + i * 0.04;
      mound.position.set(cx + (i - 1) * w * 0.18, 0.12, cz + ((i % 2) - 0.5) * d * 0.15);
      mound.castShadow = true;
      scene.add(mound);
    }
  }

  if (zone.type === 'ice') {
    const sheen = new THREE.Mesh(
      new THREE.PlaneGeometry(w * 0.7, d * 0.35),
      new THREE.MeshStandardMaterial({
        color: 0xecfeff,
        transparent: true,
        opacity: 0.35,
        roughness: 0.1,
        metalness: 0.6,
        depthWrite: false,
      }),
    );
    sheen.rotation.x = -Math.PI / 2;
    sheen.position.set(cx, 0.055, cz);
    scene.add(sheen);
  }
}

function makeFlag(color: number, label: string): THREE.Group {
  const group = new THREE.Group();
  const pole = new THREE.Mesh(
    new THREE.CylinderGeometry(0.035, 0.04, 1.35, 8),
    new THREE.MeshStandardMaterial({ color: 0x334155, metalness: 0.4, roughness: 0.45 }),
  );
  pole.position.y = 0.68;
  pole.castShadow = true;
  group.add(pole);

  const flag = new THREE.Mesh(
    new THREE.PlaneGeometry(0.55, 0.32),
    new THREE.MeshStandardMaterial({ color, side: THREE.DoubleSide, emissive: color, emissiveIntensity: 0.15 }),
  );
  flag.position.set(0.28, 1.15, 0);
  group.add(flag);

  const base = new THREE.Mesh(
    new THREE.CylinderGeometry(0.22, 0.28, 0.08, 12),
    new THREE.MeshStandardMaterial({ color: 0xcbd5e1, roughness: 0.9 }),
  );
  base.position.y = 0.04;
  group.add(base);

  const canvas = document.createElement('canvas');
  canvas.width = 128;
  canvas.height = 64;
  const ctx = canvas.getContext('2d')!;
  ctx.fillStyle = 'rgba(15, 23, 42, 0.78)';
  ctx.beginPath();
  const r = 8;
  ctx.moveTo(12, 12);
  ctx.arcTo(124, 12, 124, 52, r);
  ctx.arcTo(124, 52, 4, 52, r);
  ctx.arcTo(4, 52, 4, 12, r);
  ctx.arcTo(4, 12, 124, 12, r);
  ctx.closePath();
  ctx.fill();
  ctx.fillStyle = '#f8fafc';
  ctx.font = 'bold 22px sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(label, 64, 32);
  const sprite = new THREE.Sprite(
    new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(canvas), transparent: true, depthTest: false }),
  );
  sprite.scale.set(1.6, 0.8, 1);
  sprite.position.set(0, 1.7, 0);
  group.add(sprite);

  return group;
}

function makeTree(scale = 1): THREE.Group {
  const g = new THREE.Group();
  const trunk = new THREE.Mesh(
    new THREE.CylinderGeometry(0.08, 0.12, 0.65, 6),
    new THREE.MeshStandardMaterial({ color: 0x5b3a29, roughness: 0.95 }),
  );
  trunk.position.y = 0.32;
  trunk.castShadow = true;
  g.add(trunk);

  const greens = [0x1a3d30, 0x234f3d, 0x2d5a45];
  for (let i = 0; i < 3; i++) {
    const foliage = new THREE.Mesh(
      new THREE.ConeGeometry(0.62 - i * 0.12, 0.85, 8),
      new THREE.MeshStandardMaterial({ color: greens[i], roughness: 0.9 }),
    );
    foliage.position.y = 0.95 + i * 0.45;
    foliage.castShadow = true;
    g.add(foliage);
  }
  g.scale.setScalar(scale);
  return g;
}

function createSnowfall(): THREE.Points {
  const count = 1200;
  const positions = new Float32Array(count * 3);
  for (let i = 0; i < count; i++) {
    positions[i * 3] = (Math.random() - 0.5) * 55;
    positions[i * 3 + 1] = Math.random() * 18 + 1;
    positions[i * 3 + 2] = (Math.random() - 0.5) * 55;
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(positions, 3));
  const mat = new THREE.PointsMaterial({
    color: 0xffffff,
    size: 0.08,
    transparent: true,
    opacity: 0.75,
    depthWrite: false,
    sizeAttenuation: true,
  });
  return new THREE.Points(geo, mat);
}

export function updateSnowfall(snow: THREE.Points, dt: number, t: number): void {
  const pos = snow.geometry.attributes.position as THREE.BufferAttribute;
  for (let i = 0; i < pos.count; i++) {
    let y = pos.getY(i) - dt * (0.6 + (i % 5) * 0.15);
    let x = pos.getX(i) + Math.sin(t * 0.4 + i) * dt * 0.25;
    if (y < 0) {
      y = 14 + Math.random() * 4;
      x = (Math.random() - 0.5) * 55;
      pos.setZ(i, (Math.random() - 0.5) * 55);
    }
    pos.setY(i, y);
    pos.setX(i, x);
  }
  pos.needsUpdate = true;
}

const PATH_COLORS: Record<PlanMode, [number, number]> = {
  winter: [0x16a34a, 0x14532d],
  direct: [0xf97316, 0x9a3412],
  straight: [0xdc2626, 0x7f1d1d],
};

export function updatePathLine(
  pathMesh: THREE.Mesh,
  path: WorldPoint[],
  mode: PlanMode | boolean,
): void {
  const m: PlanMode = typeof mode === 'boolean' ? (mode ? 'winter' : 'direct') : mode;
  if (path.length < 2) {
    pathMesh.visible = false;
    return;
  }

  const points = path.map((p) => new THREE.Vector3(p.x, 0.14, p.z));
  const curve = new THREE.CatmullRomCurve3(points, false, 'catmullrom', 0.15);
  const tubularSegments = Math.max(24, path.length * 4);
  const geo = new THREE.TubeGeometry(curve, tubularSegments, 0.11, 6, false);
  pathMesh.geometry.dispose();
  pathMesh.geometry = geo;

  const mat = pathMesh.material as THREE.MeshStandardMaterial;
  mat.color.setHex(PATH_COLORS[m][0]);
  mat.emissive.setHex(PATH_COLORS[m][1]);
  pathMesh.visible = true;
}

export const START: WorldPoint = { x: -18, z: -18 };
export const GOAL: WorldPoint = { x: 18, z: 18 };

// ---------------------------------------------------------------------------
// Operator aids: packed-snow tracks and the suggested escape line
// ---------------------------------------------------------------------------

export interface TrackLayer {
  set(c: number, r: number, amount: number): void;
  clear(): void;
}

/** Darker patches where the wheels have compacted deep snow. */
export function createTrackLayer(
  scene: THREE.Scene,
  toWorld: { colToWorld(c: number): number; rowToWorld(r: number): number },
): TrackLayer {
  const group = new THREE.Group();
  scene.add(group);
  const geo = new THREE.PlaneGeometry(0.95, 0.95);
  const marks = new Map<string, THREE.Mesh>();
  return {
    set(c, r, amount) {
      const key = `${c},${r}`;
      let m = marks.get(key);
      if (!m) {
        m = new THREE.Mesh(
          geo,
          new THREE.MeshBasicMaterial({ color: 0x8b9bb0, transparent: true, depthWrite: false }),
        );
        m.rotation.x = -Math.PI / 2;
        m.position.set(toWorld.colToWorld(c), 0.065, toWorld.rowToWorld(r));
        group.add(m);
        marks.set(key, m);
      }
      (m.material as THREE.MeshBasicMaterial).opacity = 0.2 + 0.55 * amount;
    },
    clear() {
      for (const m of marks.values()) (m.material as THREE.Material).dispose();
      group.clear();
      marks.clear();
    },
  };
}

export function createEscapeMesh(scene: THREE.Scene): THREE.Mesh {
  const mesh = new THREE.Mesh(
    new THREE.BufferGeometry(),
    new THREE.MeshBasicMaterial({ color: 0x22d3ee, transparent: true, opacity: 0.9 }),
  );
  mesh.visible = false;
  scene.add(mesh);
  return mesh;
}

export function updateEscapeLine(mesh: THREE.Mesh, path: WorldPoint[]): void {
  if (path.length < 2) {
    mesh.visible = false;
    return;
  }
  const points = path.map((p) => new THREE.Vector3(p.x, 0.22, p.z));
  const curve = new THREE.CatmullRomCurve3(points, false, 'catmullrom', 0.2);
  mesh.geometry.dispose();
  mesh.geometry = new THREE.TubeGeometry(curve, Math.max(12, path.length * 4), 0.07, 6, false);
  mesh.visible = true;
}
