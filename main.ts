import * as THREE from 'three';
import { VRButton } from 'three/addons/webxr/VRButton.js';
import { Robot } from './robot/Robot';
import { NavGrid } from './navigation/grid';
import { planPath, type PlanMode, type WorldPoint } from './navigation/planner';
import { winterDriveLimits, BASE_SPEED, BASE_TURN } from './navigation/winterDrive';
import { StuckDetector } from './recovery/stuckDetect';
import { RecoveryStateMachine } from './recovery/stateMachine';
import { ManualControl } from './control/manualControl';
import { canHandover } from './control/handover';
import { Metrics } from './eval/metrics';
import { HUD, wireControls } from './ui/hud';
import {
  buildScene,
  updatePathLine,
  updateSnowfall,
  createTrackLayer,
  createEscapeMesh,
  updateEscapeLine,
  START,
  GOAL,
} from './scene/buildScene';
import { TractionModel, type TractionState } from './navigation/traction';
import { Lidar, type LidarScan, type Pose2D } from './sensing/lidar';
import { BeliefMap, type MapMode } from './sensing/beliefMap';
import { PoseEstimator } from './sensing/localization';
import { SensorViz } from './scene/sensorViz';
import { Minimap } from './ui/minimap';
import { ObstacleDemo, type Level } from './recovery/obstacleDemo';

const grid = new NavGrid();
const metrics = new Metrics();
const hud = new HUD();
const stuckDetector = new StuckDetector();
const fsm = new RecoveryStateMachine();
const manual = new ManualControl();

let planMode: PlanMode = 'winter';
const PLAN_ORDER: PlanMode[] = ['winter', 'direct', 'straight'];
let slipperiness = 0.7;
let path: WorldPoint[] = [];
let pathIndex = 0;
let missionActive = false;
let recoveryEvalPending = false;
let stageCheckTimer = 0;
let lastStuckForHandover = false;

const { scene, pathMesh, startMarker, goalMarker, snow } = buildScene();

// Traction model + operator aids (packed tracks, escape line)
const traction = new TractionModel(grid);
const tracks = createTrackLayer(scene, grid);
traction.onPacked = (c, r, amount) => tracks.set(c, r, amount);
const escapeMesh = createEscapeMesh(scene);
let escapeTimer = 0;
let hapticTimer = 0;
let tractionState: TractionState = {
  slip: 0,
  sinkage: 0,
  packed: 0,
  throttle: 0,
  digging: false,
  gentle: false,
  onDeepSnow: false,
};

function clearTraction(): void {
  traction.reset();
  tracks.clear();
  updateEscapeLine(escapeMesh, []);
}

// ---------------------------------------------------------------------------
// Sensing: lidar → pose estimate (odometry + scan matching) → robot's own map
// The planner and path follower only use the ESTIMATED pose and the robot's map.
// The true pose / true grid are used for physics, the sensor itself and the handover
// safety check (which the human operator confirms by looking).
// ---------------------------------------------------------------------------
const lidar = new Lidar();
const belief = new BeliefMap('known');
const poseEst = new PoseEstimator();
const sensorViz = new SensorViz(scene, lidar.beams);
const minimap = new Minimap(document.getElementById('minimap') as HTMLCanvasElement);
let lastScan: LidarScan | null = null;
let lidarTimer = 0;
let lastReplan = -Infinity;
let tcScale = 1; // traction control: throttle scale while path following
poseEst.reset({ x: START.x, z: START.z, yaw: Math.PI / 4 });

function truePose(): Pose2D {
  return { x: robot.position.x, z: robot.position.z, yaw: robot.yaw };
}

/** Replan from the estimated pose on the robot's map (rate limited). */
function replan(reason: string): void {
  if (planMode === 'straight') return; // the Exercise 5 baseline deliberately ignores obstacles
  const now = performance.now();
  if (now - lastReplan < 400) return;
  lastReplan = now;
  metrics.state.replans++;
  computePlans();
  hud.setMessage(reason, 'ok');
}

/** Is any of the remaining path within `radius` of these cells? */
function pathNear(cells: { c: number; r: number }[], radius = 0.8): boolean {
  for (let i = Math.max(0, pathIndex - 1); i < path.length; i++) {
    const p = path[i];
    for (const cell of cells) {
      if (Math.hypot(belief.grid.colToWorld(cell.c) - p.x, belief.grid.rowToWorld(cell.r) - p.z) < radius) {
        return true;
      }
    }
  }
  return false;
}

/** 10 Hz lidar cycle: scan, localize, map, replan if a new obstacle blocks the path. */
function sensorUpdate(dt: number, canReplan: boolean): void {
  lidarTimer -= dt;
  if (lidarTimer > 0) return;
  lidarTimer = 0.1;
  lastScan = lidar.scan(grid, truePose());
  poseEst.correct(lastScan, belief);
  if (poseEst.confident) {
    const added = belief.integrate(lastScan, poseEst.est);
    belief.clearAt(poseEst.est.x, poseEst.est.z);
    if (canReplan && added.length > 0 && pathNear(added)) {
      replan('Lidar: obstacle detected on the path — replanned around it.');
    }
  }
  drawMinimap();
}

function drawMinimap(): void {
  const t = truePose();
  minimap.draw(belief, {
    path: path.slice(Math.max(0, pathIndex - 1)),
    scan: lastScan,
    est: poseEst.est,
    truth: t,
    odom: poseEst.odom,
    estError: Math.hypot(poseEst.est.x - t.x, poseEst.est.z - t.z),
    odomError: Math.hypot(poseEst.odom.x - t.x, poseEst.odom.z - t.z),
    confident: poseEst.confident,
  });
  const err = Math.hypot(poseEst.est.x - t.x, poseEst.est.z - t.z);
  if (err > metrics.state.locErrorMax) metrics.state.locErrorMax = err;
}

/**
 * Bumper: if the robot keeps pushing into something for 0.6 s while driving on its own,
 * mark the cell in front of it as an obstacle and replan (catches anything the lidar missed).
 */
let bumpTime = 0;
function updateBumper(bumped: boolean, dt: number): void {
  if (!bumped || fsm.mode !== 'autonomous' || !missionActive) {
    bumpTime = 0;
    return;
  }
  bumpTime += dt;
  if (bumpTime < 0.6) return;
  bumpTime = 0;
  const e = poseEst.est;
  const marked =
    belief.markObstacle(e.x + Math.sin(e.yaw) * 0.9, e.z + Math.cos(e.yaw) * 0.9) ||
    belief.markObstacle(e.x + Math.sin(e.yaw) * 1.4, e.z + Math.cos(e.yaw) * 1.4);
  lastReplan = -Infinity;
  replan(marked ? 'Bumper: blocked by an obstacle — marked it and replanned.' : 'Bumper: blocked — replanned.');
}

/** The robot was placed somewhere directly (reset, demo, force into snow). */
function teleportEstimate(): void {
  poseEst.teleport(truePose());
}

// Floating minimap panel for the headset (HTML panels are invisible in VR)
const minimapPanel = minimap.makePanel(0.7);
minimapPanel.position.set(-0.85, 1.25, -1.2);
minimapPanel.rotation.y = 0.45;
minimapPanel.visible = false;
startMarker.position.set(START.x, 0, START.z);
goalMarker.position.set(GOAL.x, 0, GOAL.z);

const robot = new Robot();
robot.setPose(START.x, START.z, Math.PI / 4);
scene.add(robot.group);
const demo = new ObstacleDemo(scene, robot, grid);

const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.setSize(window.innerWidth, window.innerHeight);
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.05;
renderer.xr.enabled = true;
document.getElementById('app')!.appendChild(renderer.domElement);

const vrSlot = document.getElementById('vr-button-slot')!;
vrSlot.appendChild(VRButton.createButton(renderer));

const camera = new THREE.PerspectiveCamera(55, window.innerWidth / window.innerHeight, 0.1, 200);
camera.position.set(START.x - 9, 12, START.z - 11);
camera.lookAt(START.x, 0.5, START.z);

const camLook = new THREE.Vector3(START.x, 0.5, START.z);

// XR camera rig follows robot when in session
const xrRig = new THREE.Group();
xrRig.add(camera);
scene.add(xrRig);

const controller0 = renderer.xr.getController(0);
const controller1 = renderer.xr.getController(1);
// Controllers must live inside the rig, otherwise their rays stay at the world
// origin while the camera rig follows the robot.
xrRig.add(controller0);
xrRig.add(controller1);
xrRig.add(minimapPanel);

// ---------------------------------------------------------------------------
// Direct XR gamepad input
// Reads every input source of the live XR session each frame, so the thumbstick
// works with real Quest controllers and with the Immersive Web Emulator.
// xr-standard mapping: axes[2]/[3] = thumbstick, buttons[0] = trigger,
// buttons[1] = grip (squeeze), buttons[4] = A/X, buttons[5] = B/Y.
// ---------------------------------------------------------------------------
const STICK_DEADZONE = 0.15;
const prevButtons = new Map<string, boolean[]>();

interface XRDriveInput {
  forward: number;
  yaw: number;
  active: boolean; // stick pushed beyond the deadzone
  triggerPressed: boolean; // rising edge
  gripPressed: boolean; // rising edge
  aPressed: boolean; // rising edge (A or X)
}

function deadzone(v: number): number {
  if (Math.abs(v) < STICK_DEADZONE) return 0;
  return Math.sign(v) * (Math.abs(v) - STICK_DEADZONE) / (1 - STICK_DEADZONE);
}

function readXRInput(): XRDriveInput {
  const out: XRDriveInput = {
    forward: 0,
    yaw: 0,
    active: false,
    triggerPressed: false,
    gripPressed: false,
    aPressed: false,
  };
  const session = renderer.xr.getSession();
  if (!session) return out;

  for (const src of session.inputSources) {
    const gp = src.gamepad;
    if (!gp) continue; // hand-tracking sources have no gamepad

    // Prefer the thumbstick (axes 2/3); fall back to axes 0/1 on simpler devices.
    let sx = gp.axes.length >= 4 ? gp.axes[2] : 0;
    let sy = gp.axes.length >= 4 ? gp.axes[3] : 0;
    if (sx === 0 && sy === 0 && gp.axes.length >= 2) {
      sx = gp.axes[0];
      sy = gp.axes[1];
    }
    sx = deadzone(sx);
    sy = deadzone(sy);

    // Stick up (negative Y) = forward. Stick right = turn right (negative yaw rate).
    if (Math.abs(sy) > Math.abs(out.forward)) out.forward = -sy;
    if (Math.abs(sx) > Math.abs(out.yaw)) out.yaw = -sx;

    const key = `${src.handedness}`;
    const prev = prevButtons.get(key) ?? [];
    const now = gp.buttons.map((b) => b.pressed);
    const rose = (i: number) => !!now[i] && !prev[i];
    if (rose(0)) out.triggerPressed = true;
    if (rose(1)) out.gripPressed = true;
    if (rose(4)) out.aPressed = true;
    prevButtons.set(key, now);
  }

  out.forward = THREE.MathUtils.clamp(out.forward, -1, 1);
  out.yaw = THREE.MathUtils.clamp(out.yaw, -1, 1);
  out.active = out.forward !== 0 || out.yaw !== 0;
  return out;
}

function attachController(controller: THREE.XRTargetRaySpace, inputSource: XRInputSource): void {
  manual.bindController(controller, inputSource);
  if (controller.children.length === 0) {
    const geometry = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(0, 0, 0),
      new THREE.Vector3(0, 0, -1),
    ]);
    const line = new THREE.Line(geometry, new THREE.LineBasicMaterial({ color: 0x93c5fd }));
    line.scale.z = 1.2;
    controller.add(line);
  }
}

controller0.addEventListener('connected', (event) => {
  attachController(controller0, event.data);
});
controller1.addEventListener('connected', (event) => {
  attachController(controller1, event.data);
});

renderer.xr.addEventListener('sessionstart', () => {
  metrics.markTakeoverRequested(performance.now());
  hud.setMessage('XR session started — take control when help is signaled (or anytime).', 'ok');
});

window.addEventListener('resize', () => {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
});

function computePlans(): void {
  // Plan on the robot's OWN map from where it THINKS it is
  const from = poseEst.est;
  const winter = planPath(belief.grid, from, GOAL, 'winter');
  const direct = planPath(belief.grid, from, GOAL, 'direct');
  const straight = planPath(belief.grid, from, GOAL, 'straight');
  metrics.recordPlans(winter, direct, straight);
  const chosen = planMode === 'winter' ? winter : planMode === 'direct' ? direct : straight;
  if (chosen) {
    path = chosen.path;
    pathIndex = 0;
    updatePathLine(pathMesh, path, planMode);
    metrics.state.planningMode = chosen.mode;
  } else {
    path = [];
    updatePathLine(pathMesh, [], planMode);
    hud.setMessage('No path found to goal.', 'error');
  }
  hud.renderMetrics(metrics, slipperiness);
}

function startMission(): void {
  demo.clear();
  missionActive = true;
  stuckDetector.reset();
  recoveryEvalPending = false;
  fsm.enterPlanning();
  hud.setMode('planning');
  computePlans();
  if (path.length > 0) {
    fsm.enterAutonomous();
    robot.setStatusColor(0x22c55e, 0x166534);
    robot.setHelpVisible(false);
    hud.setMode('autonomous');
    hud.setState(fsm.label());
    const messages: Record<PlanMode, [string, '' | 'ok' | 'error']> = {
      winter: ['Winter A* active — goes around obstacles and avoids costly snow/ice.', 'ok'],
      direct: ['Shortest A* active — goes around obstacles but may cross snow/ice.', 'ok'],
      straight: [
        `Straight line (Exercise 5) — ignores the map, crosses ${metrics.state.straightObstacleCrossings} obstacle cells.`,
        'error',
      ],
    };
    hud.setMessage(...messages[planMode]);
  }
  updateButtons();
}

function resetSim(): void {
  demo.clear();
  missionActive = false;
  path = [];
  pathIndex = 0;
  stuckDetector.reset();
  recoveryEvalPending = false;
  fsm.enterIdle();
  robot.setPose(START.x, START.z, Math.PI / 4);
  poseEst.reset(truePose());
  belief.reset();
  lastScan = null;
  robot.setHelpVisible(false);
  robot.setStatusColor(0x94a3b8, 0x475569);
  updatePathLine(pathMesh, [], planMode);
  metrics.resetAll();
  clearTraction();
  metrics.state.planningMode = planMode;
  hud.setMode('idle');
  hud.setState('Waiting to start');
  hud.setMessage('');
  hud.renderMetrics(metrics, slipperiness);
  updateButtons();
}

function forceIntoSnow(): void {
  demo.clear();
  // Place robot in deep snow and immediately run recovery demo path
  robot.setPose(-2, 0, 0);
  // Story: the robot drove north into the drift and dug itself in.
  // Its own wheels packed the snow behind it, which is the best way back out.
  clearTraction();
  traction.seedTrack({ x: -2, z: -7 }, { x: -2, z: -0.6 }, 0.8);
  traction.sinkage = 0.6;
  teleportEstimate();
  stuckDetector.reset();
  missionActive = true;
  path = [{ x: 18, z: 18 }];
  pathIndex = 0;
  updatePathLine(
    pathMesh,
    [
      { x: robot.position.x, z: robot.position.z },
      { x: 18, z: 18 },
    ],
    planMode,
  );
  // Seed stuck window so detection / recovery kicks in reliably for demos
  for (let i = 0; i < 8; i++) {
    stuckDetector.push(2.0, 0.02, 0.12);
  }
  fsm.enterAutonomous();
  hud.setMode('autonomous');
  hud.setMessage('Forced into deep snow — expect slip and recovery.', 'error');
  maybeStartRecovery();
  updateButtons();
}

function requestTakeover(): void {
  if (fsm.mode === 'manual') return;
  demo.stop();
  metrics.markTakeoverRequested(performance.now());
  fsm.enterManual();
  robot.setHelpVisible(true);
  robot.setStatusColor(0x3b82f6, 0x1d4ed8);
  hud.setMode('manual');
  hud.setState(fsm.label());
  hud.setMessage('Manual control — WASD/QE or XR thumbstick. Drive to clear ground.', 'ok');
  updateButtons();
}

function confirmHandover(): void {
  const pose = robot.getPose();
  const check = canHandover(fsm.mode, grid, pose.x, pose.z, lastStuckForHandover);
  if (!check.allowed) {
    metrics.state.handoverBlocked++;
    hud.setMessage(check.reason, 'error');
    hud.renderMetrics(metrics, slipperiness);
    return;
  }
  metrics.state.handoverAllowed++;
  robot.setHelpVisible(false);
  stuckDetector.reset();
  computePlans();
  fsm.enterAutonomous();
  robot.setStatusColor(0x22c55e, 0x166534);
  hud.setMode('autonomous');
  hud.setState(fsm.label());
  hud.setMessage('Handover confirmed — autonomous navigation resumed.', 'ok');
  hud.renderMetrics(metrics, slipperiness);
  updateButtons();
}

function startObstacle(level: Level): void {
  missionActive = false;
  path = [];
  stuckDetector.reset();
  recoveryEvalPending = false;
  lastStuckForHandover = false;
  updatePathLine(pathMesh, [], planMode);
  demo.start(level);
  teleportEstimate();
  fsm.mode = 'recoveryRock';
  robot.setHelpVisible(false);
  robot.setStatusColor(0xf59e0b, 0xb45309);
  hud.setMode(fsm.mode);
  hud.setMessage('');
}

for (const level of [1, 2, 3, 4] as Level[]) {
  const button = document.getElementById(`btn-obs-${level}`) as HTMLButtonElement;
  button.addEventListener('click', () => {
    button.blur();
    startObstacle(level);
  });
}

renderer.xr.addEventListener('sessionend', () => {
  xrRig.position.set(0, 0, 0);
  prevButtons.clear();
});

// HTML panels are invisible inside the headset, so show instructions in the scene
const signCanvas = document.createElement('canvas');
signCanvas.width = 1024;
signCanvas.height = 128;
const signTexture = new THREE.CanvasTexture(signCanvas);
const sign = new THREE.Sprite(new THREE.SpriteMaterial({ map: signTexture, depthTest: false }));
sign.scale.set(3.2, 0.4, 1);
sign.visible = false;
scene.add(sign);
let signText = '';

function manualAdvice(): { text: string; bg: string } {
  const pct = Math.round((1 - tractionState.slip) * 20) * 5; // 5 % steps
  if (canHandover(fsm.mode, grid, robot.position.x, robot.position.z, lastStuckForHandover).allowed) {
    return { text: `Clear ground  |  GRIP: hand back`, bg: '#065f46' };
  }
  if (tractionState.digging) {
    return { text: `Grip ${pct}%  |  EASE OFF - wheels digging in`, bg: '#7f1d1d' };
  }
  if (tractionState.onDeepSnow && tractionState.packed > 0.3) {
    return { text: `Grip ${pct}%  |  On your tracks - keep it gentle`, bg: '#1e3a8a' };
  }
  if (tractionState.onDeepSnow) {
    return { text: `Grip ${pct}%  |  Half stick, follow cyan line`, bg: '#0c1522' };
  }
  return { text: 'Thumbstick: drive  |  GRIP: hand back', bg: '#0c1522' };
}

function updateSign(): void {
  let bg = '#0c1522';
  let text =
    fsm.mode === 'help' ? 'STUCK! Pull TRIGGER to take over'
    : fsm.mode === 'idle' ? 'A: start mission  |  Thumbstick: drive'
    : '';
  if (fsm.mode === 'manual') ({ text, bg } = manualAdvice());
  sign.visible = renderer.xr.isPresenting && text !== '';
  sign.position.set(robot.position.x, 2.1, robot.position.z);
  if (text === signText) return;
  signText = text;
  const ctx = signCanvas.getContext('2d')!;
  ctx.fillStyle = bg;
  ctx.fillRect(0, 0, 1024, 128);
  ctx.fillStyle = '#ffffff';
  ctx.font = 'bold 48px sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(text, 512, 64);
  signTexture.needsUpdate = true;
}

function updateButtons(): void {
  const canTake =
    fsm.mode === 'idle' ||
    fsm.mode === 'help' ||
    fsm.mode === 'autonomous' ||
    fsm.isRecovery() ||
    fsm.mode === 'stuck';
  const hand = canHandover(fsm.mode, grid, robot.position.x, robot.position.z, lastStuckForHandover);
  hud.setButtons({
    takeoverEnabled: canTake && fsm.mode !== 'manual',
    handoverEnabled: fsm.mode === 'manual' && hand.allowed,
  });
}

const btnMap = document.getElementById('btn-map') as HTMLButtonElement;
const btnRays = document.getElementById('btn-lidar') as HTMLButtonElement;
function setMapMode(mode: MapMode): void {
  belief.reset(mode);
  metrics.state.mapMode = mode;
  btnMap.textContent = mode === 'known' ? 'Map: Known' : 'Map: Unknown (SLAM)';
  teleportEstimate();
  lastScan = null;
  if (missionActive && fsm.mode === 'autonomous') computePlans();
  hud.setMessage(
    mode === 'known'
      ? 'Known map: the robot starts with the static map; lidar adds new obstacles.'
      : 'Unknown map: the robot starts with an empty map and builds it with lidar while localizing (SLAM).',
    'ok',
  );
  hud.renderMetrics(metrics, slipperiness);
  drawMinimap();
}
btnMap.addEventListener('click', () => {
  btnMap.blur();
  setMapMode(belief.mode === 'known' ? 'unknown' : 'known');
});
btnRays.addEventListener('click', () => {
  btnRays.blur();
  sensorViz.showRays = !sensorViz.showRays;
  btnRays.textContent = sensorViz.showRays ? 'Lidar rays: On' : 'Lidar rays: Off';
});

wireControls({
  onStart: startMission,
  onTogglePlan: () => {
    planMode = PLAN_ORDER[(PLAN_ORDER.indexOf(planMode) + 1) % PLAN_ORDER.length];
    hud.setPlanMode(planMode);
    metrics.state.planningMode = planMode;
    if (missionActive && (fsm.mode === 'autonomous' || fsm.mode === 'idle' || fsm.mode === 'planning')) {
      computePlans();
      fsm.enterAutonomous();
    }
    hud.renderMetrics(metrics, slipperiness);
  },
  onForceStuck: forceIntoSnow,
  onTakeover: requestTakeover,
  onHandover: confirmHandover,
  onReset: resetSim,
  onSlip: (v) => {
    slipperiness = v;
    hud.setSlipDisplay(v);
    hud.renderMetrics(metrics, slipperiness);
  },
});

hud.setPlanMode(planMode);
hud.setSlipDisplay(slipperiness);
hud.renderMetrics(metrics, slipperiness);
robot.setStatusColor(0x94a3b8, 0x475569);
updateButtons();

function followPath(dt: number): { forward: number; yawRate: number } {
  if (pathIndex >= path.length) {
    return { forward: 0, yawRate: 0 };
  }
  const est = poseEst.est;
  const target = path[pathIndex];
  const dx = target.x - est.x;
  const dz = target.z - est.z;
  const dist = Math.hypot(dx, dz);
  if (dist < 0.55) {
    pathIndex++;
    return followPath(dt);
  }
  const desiredYaw = Math.atan2(dx, dz);
  let err = desiredYaw - est.yaw;
  while (err > Math.PI) err -= Math.PI * 2;
  while (err < -Math.PI) err += Math.PI * 2;

  let limits = winterDriveLimits(belief.grid, est.x, est.z);
  if (limits.zoneType === 'obstacle') {
    // Hugging a wall, the estimate can sit a few cm inside the wall cell. Creep instead of
    // stopping (a speed limit of 0 here used to freeze the robot next to walls).
    limits = { ...limits, maxSpeed: BASE_SPEED * 0.4, maxTurn: BASE_TURN * 0.6 };
  }
  const yawRate = THREE.MathUtils.clamp(err * 2.5, -limits.maxTurn, limits.maxTurn);
  const speedFactor = Math.cos(THREE.MathUtils.clamp(err, -1.2, 1.2));
  // Traction control: when the wheels slip, back off the throttle until they grip again
  // (floor 0.45 = the "gentle" throttle band of the traction model, not a crawl)
  tcScale =
    tractionState.slip > 0.5 ? Math.max(0.45, tcScale - dt * 2) : Math.min(1, tcScale + dt * 0.5);
  const forward = limits.maxSpeed * Math.max(0.15, speedFactor) * tcScale;
  return { forward, yawRate };
}


/** Escape line, traction read-out and controller vibration while the operator drives. */
function updateOperatorAids(dt: number): void {
  const operatorNeeded = fsm.mode === 'manual' || fsm.mode === 'help';
  escapeTimer -= dt;
  if (!operatorNeeded) {
    if (escapeMesh.visible) updateEscapeLine(escapeMesh, []);
  } else if (escapeTimer <= 0) {
    escapeTimer = 0.4;
    updateEscapeLine(escapeMesh, traction.escapeRoute(robot.position.x, robot.position.z));
  }

  if (fsm.mode !== 'manual') return;
  const s = tractionState;
  hud.setState(
    `Manual · grip ${Math.round((1 - s.slip) * 100)}% · throttle ${Math.round(Math.min(s.throttle, 1) * 100)}%` +
      (s.onDeepSnow ? ` · dug in ${Math.round(s.sinkage * 100)}%` : '') +
      (s.digging ? ' · EASE OFF' : s.gentle && s.onDeepSnow ? ' · gentle ✓' : ''),
  );

  // Vibrate the XR controllers while the wheels are spinning, so the operator feels it
  hapticTimer -= dt;
  const session = renderer.xr.getSession();
  if (session && s.digging && hapticTimer <= 0) {
    hapticTimer = 0.12;
    for (const src of session.inputSources) {
      const actuators = (src.gamepad as unknown as { hapticActuators?: { pulse?: (v: number, ms: number) => unknown }[] } | undefined)
        ?.hapticActuators;
      try {
        actuators?.[0]?.pulse?.(Math.min(1, 0.3 + s.sinkage * 0.7), 80);
      } catch {
        /* haptics not supported (e.g. emulator) */
      }
    }
  }
}

function maybeStartRecovery(): void {
  metrics.markRecoveryAttempt();
  recoveryEvalPending = true;
  stageCheckTimer = 0;
  fsm.beginStuck(robot.yaw);
  robot.setStatusColor(0xf59e0b, 0xb45309);
  robot.setHelpVisible(false);
  hud.setMode(fsm.mode);
  hud.setState(fsm.label());
  hud.setMessage('Stuck detected — starting winter recovery sequence.');
  hud.renderMetrics(metrics, slipperiness);
  updateButtons();
}

const clock = new THREE.Clock();

function animate(): void {
  // Allow larger steps so recovery timing stays real-time even if the tab is briefly throttled
  const dt = Math.min(Math.max(clock.getDelta(), 0), 0.1);
  const t = clock.elapsedTime;

  manual.updateXR([controller0, controller1]);
  const input = manual.sample();
  const xr = readXRInput();

  // XR thumbstick overrides keyboard drive values while it is pushed
  const driveForward = xr.active ? xr.forward : input.forward;
  const driveYaw = xr.active ? xr.yaw : input.yaw;

  // A / X button: start a mission from idle (HTML buttons are not clickable in VR)
  if (xr.aPressed && fsm.mode === 'idle') {
    startMission();
  }

  // Takeover: Space, trigger, or simply pushing the thumbstick while in XR
  const wantsTakeover = input.takeoverPressed || xr.triggerPressed || xr.active;
  if (wantsTakeover && fsm.mode !== 'manual') {
    requestTakeover();
  }
  if ((input.handoverPressed || xr.gripPressed) && fsm.mode === 'manual') {
    confirmHandover();
  }

  if (demo.active) {
    const step = demo.update(dt);
    teleportEstimate();
    sensorUpdate(dt, false);
    sensorViz.update(truePose(), lastScan, poseEst.est, true);
    minimapPanel.visible = renderer.xr.isPresenting;
    hud.setState(step.label);
    if (step.result === 'passed') {
      missionActive = true;
      computePlans();
      fsm.enterAutonomous();
      robot.setStatusColor(0x22c55e, 0x166534);
      hud.setMode('autonomous');
    } else if (step.result === 'help') {
      missionActive = true;
      fsm.enterHelp();
      metrics.resetSession();
      metrics.markTakeoverRequested(performance.now());
      robot.setStatusColor(0xef4444, 0xb91c1c);
      hud.setMode('help');
      hud.setMessage(step.label, 'error');
    }
    // Close side view so the movements are visible
    const p = robot.position;
    if (renderer.xr.isPresenting) {
      xrRig.position.set(p.x, 0, p.z + 3.5);
    } else {
      camera.position.lerp(new THREE.Vector3(p.x + 0.5, 2.4, p.z + 5.5), 1 - Math.pow(0.001, dt));
      camLook.set(p.x, 0.3, p.z);
      camera.lookAt(camLook);
    }
    robot.updateHelpPulse(t);
    updateSnowfall(snow, dt, t);
    updateSign();
    updateButtons();
    renderer.render(scene, camera);
    return;
  }

  const pose = robot.getPose();
  const zone = grid.cellAtWorld(pose.x, pose.z).type;
  // Slip from the previous frame, for the recovery checks below
  const lastSlip = tractionState.slip;

  let cmdForward = 0;
  let cmdYaw = 0;

  if (fsm.mode === 'manual') {
    const limits = winterDriveLimits(grid, pose.x, pose.z);
    // Manual: same wheels, same terrain limits and same slip as autonomy — no extra power.
    // The operator's advantage is throttle control and choosing the escape direction.
    cmdForward = driveForward * limits.maxSpeed;
    cmdYaw = driveYaw * Math.max(limits.maxTurn, BASE_TURN * 0.6);
    if (Math.abs(driveForward) > 0.05 || Math.abs(driveYaw) > 0.05) {
      const before = metrics.takeoverResponseSec();
      metrics.markFirstManualCommand(performance.now());
      if (before == null && metrics.takeoverResponseSec() != null) {
        hud.renderMetrics(metrics, slipperiness);
      }
    }
  } else if (fsm.isRecovery()) {
    stageCheckTimer += dt;
    const stageStillStuck = stuckDetector.isStuck() || lastSlip > 0.55;
    // Escape if moved onto clearer ground with traction
    const escaped =
      !grid.isHighRisk(pose.x, pose.z) &&
      stuckDetector.slipRatio() < 0.45 &&
      stageCheckTimer > 0.35;

    // At high slipperiness, make escape harder during recovery evaluation
    const escapeChanceBoost = slipperiness < 0.35;
    const blockedEscape = slipperiness > 0.85 && grid.cellAtWorld(pose.x, pose.z).type === 'deepSnow';

    const result = fsm.update(
      dt,
      pose.yaw,
      escaped && !blockedEscape && (escapeChanceBoost || stuckDetector.slipRatio() < 0.5),
      stageStillStuck || blockedEscape,
    );

    if (result.command) {
      cmdForward = result.command.forward;
      cmdYaw = result.command.yawRate;
    }

    if (result.escaped && recoveryEvalPending) {
      metrics.markRecoverySuccess();
      recoveryEvalPending = false;
      hud.setMessage(result.label, 'ok');
      hud.renderMetrics(metrics, slipperiness);
    }
    if (result.failed) {
      recoveryEvalPending = false;
      robot.setHelpVisible(true);
      robot.setStatusColor(0xef4444, 0xb91c1c);
      hud.setMessage('All recovery stages failed — operator help requested.', 'error');
      hud.renderMetrics(metrics, slipperiness);
      metrics.markTakeoverRequested(performance.now());
    }
    hud.setMode(fsm.mode);
    hud.setState(result.label);
  } else if (fsm.mode === 'autonomous' && missionActive) {
    const follow = followPath(dt);
    cmdForward = follow.forward;
    cmdYaw = follow.yawRate;

    if (path.length === 0) {
      // No path on the robot's map right now: wait and try again
      cmdForward = 0;
      cmdYaw = 0;
      if (performance.now() - lastReplan > 1500) replan('No path on the current map — retrying.');
    } else if (pathIndex >= path.length) {
      missionActive = false;
      fsm.enterIdle();
      hud.setMode('idle');
      hud.setState('Goal reached');
      hud.setMessage('Delivery complete.', 'ok');
      robot.setStatusColor(0x22c55e, 0x166534);
    }
  } else if (fsm.mode === 'help') {
    cmdForward = 0;
    cmdYaw = 0;
    robot.setHelpVisible(true);
  }

  // Traction depends on how hard the wheels are driven relative to what this terrain allows
  const driveLimits = winterDriveLimits(grid, pose.x, pose.z);
  const throttle = Math.abs(cmdForward) / Math.max(driveLimits.maxSpeed, 0.05);
  tractionState = traction.update(pose.x, pose.z, throttle, slipperiness, dt);
  const slip = tractionState.slip;

  const before = robot.getPose();
  robot.drive(cmdForward, cmdYaw, slip, dt);
  // Solid obstacles cannot be driven through: slide along the wall if possible
  let bumped = false;
  const isWall = (x: number, z: number) => grid.cellAtWorld(x, z).type === 'obstacle';
  if (isWall(robot.position.x, robot.position.z)) {
    bumped = true;
    if (!isWall(robot.position.x, before.z)) robot.position.z = before.z;
    else if (!isWall(before.x, robot.position.z)) robot.position.x = before.x;
    else {
      robot.position.x = before.x;
      robot.position.z = before.z;
    }
  }
  const disp = Math.hypot(robot.position.x - before.x, robot.position.z - before.z);
  updateBumper(bumped, dt);
  traction.pack(robot.position.x, robot.position.z, disp);

  // Wheel encoders report the commanded wheel speed, even when the wheels are spinning
  poseEst.predict(cmdForward, cmdYaw, dt);
  const autonomousDriving = fsm.mode === 'autonomous' && missionActive;
  sensorUpdate(dt, autonomousDriving);
  sensorViz.update(truePose(), lastScan, poseEst.est, true);
  // Unknown map: the wheels "feel" snow and ice that a 2D lidar cannot see
  if (
    belief.mode === 'unknown' &&
    Math.abs(cmdForward) > 0.3 &&
    belief.learnTerrain(poseEst.est.x, poseEst.est.z, tractionState.slip) &&
    autonomousDriving &&
    planMode === 'winter'
  ) {
    replan('Wheels slipping — marked deep snow / ice on the map and replanned.');
  }
  const isStuck = stuckDetector.push(cmdForward, disp, dt);
  // Live stuck signal for handover gate (zone checks are separate in canHandover)
  lastStuckForHandover = isStuck && Math.abs(robot.commandedSpeed) > 0.25;

  if (fsm.mode === 'autonomous' && missionActive && isStuck && Math.abs(cmdForward) > 0.3) {
    fsm.mode = 'stuck';
    maybeStartRecovery();
  }

  robot.updateHelpPulse(t);
  updateSnowfall(snow, dt, t);

  // Desktop chase camera when not presenting XR
  if (!renderer.xr.isPresenting) {
    const behind = 10;
    const height = 11.5;
    const camTarget = new THREE.Vector3(
      robot.position.x - Math.sin(robot.yaw) * behind * 0.35 - 7.5,
      height,
      robot.position.z - Math.cos(robot.yaw) * behind * 0.35 - 9,
    );
    camera.position.lerp(camTarget, 1 - Math.pow(0.0008, dt));
    camLook.lerp(
      new THREE.Vector3(robot.position.x, 0.55, robot.position.z),
      1 - Math.pow(0.0005, dt),
    );
    camera.lookAt(camLook);
  } else {
    xrRig.position.set(robot.position.x, 0, robot.position.z + 3.5);
  }

  updateOperatorAids(dt);
  minimapPanel.visible = renderer.xr.isPresenting;
  updateSign();
  hud.setPosition(robot.position.x, robot.position.z, robot.yaw, zone);
  updateButtons();

  renderer.render(scene, camera);
}

renderer.setAnimationLoop(animate);
