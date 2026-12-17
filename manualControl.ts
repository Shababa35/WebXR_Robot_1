import * as THREE from 'three';

export interface ManualInput {
  forward: number;
  yaw: number;
  takeoverPressed: boolean;
  handoverPressed: boolean;
}

export class ManualControl {
  private keys = new Set<string>();
  private takeoverEdge = false;
  private handoverEdge = false;
  private xrForward = 0;
  private xrYaw = 0;
  private xrTakeover = false;
  private xrHandover = false;
  private prevSelect = false;
  private prevSqueeze = false;

  readonly desktopEnabled = true;

  constructor() {
    window.addEventListener('keydown', (e) => {
      this.keys.add(e.code);
      if (e.code === 'Space') {
        e.preventDefault();
        this.takeoverEdge = true;
      }
      if (e.code === 'Enter') {
        e.preventDefault();
        this.handoverEdge = true;
      }
    });
    window.addEventListener('keyup', (e) => {
      this.keys.delete(e.code);
    });
  }

  /** Poll XR gamepads attached to controllers. */
  updateXR(controllers: THREE.XRTargetRaySpace[]): void {
    this.xrForward = 0;
    this.xrYaw = 0;
    let select = false;
    let squeeze = false;

    for (const controller of controllers) {
      const inputSource = controller.userData.inputSource as XRInputSource | undefined;
      const gp = inputSource?.gamepad;

      if (!gp) continue;

      const axes = gp.axes;
      if (axes.length >= 4) {
        // Common layout: axes[2], axes[3] thumbstick
        this.xrForward += -axes[3];
        this.xrYaw += -axes[2];
      } else if (axes.length >= 2) {
        this.xrForward += -axes[1];
        this.xrYaw += -axes[0];
      }

      for (const btn of gp.buttons) {
        if (btn.pressed) {
          if (btn === gp.buttons[0]) select = true;
          if (btn === gp.buttons[1]) squeeze = true;
        }
      }
      // Fallback: any pressed button 0 / 1
      if (gp.buttons[0]?.pressed) select = true;
      if (gp.buttons[1]?.pressed) squeeze = true;
    }

    if (select && !this.prevSelect) this.xrTakeover = true;
    if (squeeze && !this.prevSqueeze) this.xrHandover = true;
    this.prevSelect = select;
    this.prevSqueeze = squeeze;

    this.xrForward = THREE.MathUtils.clamp(this.xrForward, -1, 1);
    this.xrYaw = THREE.MathUtils.clamp(this.xrYaw, -1, 1);
  }

  /** Attach inputSource refs when controllers connect. */
  bindController(controller: THREE.XRTargetRaySpace, inputSource: XRInputSource): void {
    controller.userData.inputSource = inputSource;
  }

  sample(): ManualInput {
    let forward = 0;
    let yaw = 0;

    if (this.keys.has('KeyW') || this.keys.has('ArrowUp')) forward += 1;
    if (this.keys.has('KeyS') || this.keys.has('ArrowDown')) forward -= 1;
    if (this.keys.has('KeyA') || this.keys.has('ArrowLeft')) yaw += 1;
    if (this.keys.has('KeyD') || this.keys.has('ArrowRight')) yaw -= 1;
    if (this.keys.has('KeyQ')) yaw += 1;
    if (this.keys.has('KeyE')) yaw -= 1;

    // Keyboard keys are all-or-nothing; hold Shift for a gentle 40 % throttle
    if (this.keys.has('ShiftLeft') || this.keys.has('ShiftRight')) forward *= 0.4;

    forward = THREE.MathUtils.clamp(forward + this.xrForward, -1, 1);
    yaw = THREE.MathUtils.clamp(yaw + this.xrYaw, -1, 1);

    const takeoverPressed = this.takeoverEdge || this.xrTakeover;
    const handoverPressed = this.handoverEdge || this.xrHandover;
    this.takeoverEdge = false;
    this.handoverEdge = false;
    this.xrTakeover = false;
    this.xrHandover = false;

    return { forward, yaw, takeoverPressed, handoverPressed };
  }
}
