export type RobotMode =
  | 'idle'
  | 'planning'
  | 'autonomous'
  | 'stuck'
  | 'recoveryRock'
  | 'recoveryReverse'
  | 'recoveryRotate'
  | 'help'
  | 'manual';

export interface RecoveryCommand {
  forward: number;
  yawRate: number;
}

export interface RecoveryResult {
  mode: RobotMode;
  command: RecoveryCommand | null;
  escaped: boolean;
  failed: boolean;
  label: string;
}

/**
 * Three-stage winter recovery: rock → reverse hard → rotate & retry → help.
 */
export class RecoveryStateMachine {
  mode: RobotMode = 'idle';
  private stageElapsed = 0;
  private rockPhase = 0;
  private rotateTargetYaw = 0;
  private attempts = 0;

  readonly rockDuration = 1.8;
  readonly reverseDuration = 1.4;
  readonly rotateDuration = 1.6;

  beginStuck(_currentYaw: number): void {
    this.mode = 'recoveryRock';
    this.stageElapsed = 0;
    this.rockPhase = 0;
    this.attempts = 0;
  }

  enterHelp(): void {
    this.mode = 'help';
    this.stageElapsed = 0;
  }

  enterManual(): void {
    this.mode = 'manual';
    this.stageElapsed = 0;
  }

  enterAutonomous(): void {
    this.mode = 'autonomous';
    this.stageElapsed = 0;
  }

  enterIdle(): void {
    this.mode = 'idle';
    this.stageElapsed = 0;
  }

  enterPlanning(): void {
    this.mode = 'planning';
  }

  /**
   * Advance recovery. `escaped` should be true if robot moved onto better traction.
   * `stillStuck` true if stuck detector still fires after a stage.
   */
  update(
    dt: number,
    currentYaw: number,
    escaped: boolean,
    stageStillStuck: boolean,
  ): RecoveryResult {
    if (
      this.mode !== 'recoveryRock' &&
      this.mode !== 'recoveryReverse' &&
      this.mode !== 'recoveryRotate'
    ) {
      return {
        mode: this.mode,
        command: null,
        escaped: false,
        failed: false,
        label: this.label(),
      };
    }

    if (escaped) {
      this.mode = 'autonomous';
      return {
        mode: this.mode,
        command: { forward: 0, yawRate: 0 },
        escaped: true,
        failed: false,
        label: 'Escaped — resuming autonomous',
      };
    }

    this.stageElapsed += dt;

    if (this.mode === 'recoveryRock') {
      this.rockPhase += dt * 3.2;
      const forward = Math.sin(this.rockPhase) * 1.6;
      if (this.stageElapsed >= this.rockDuration) {
        if (stageStillStuck) {
          this.mode = 'recoveryReverse';
          this.stageElapsed = 0;
        } else {
          this.mode = 'autonomous';
          return {
            mode: this.mode,
            command: { forward: 0, yawRate: 0 },
            escaped: true,
            failed: false,
            label: 'Rock succeeded',
          };
        }
      }
      return {
        mode: this.mode,
        command: { forward, yawRate: 0 },
        escaped: false,
        failed: false,
        label: this.label(),
      };
    }

    if (this.mode === 'recoveryReverse') {
      if (this.stageElapsed >= this.reverseDuration) {
        if (stageStillStuck) {
          this.mode = 'recoveryRotate';
          this.stageElapsed = 0;
          this.rotateTargetYaw = currentYaw + (Math.PI / 2) * (this.attempts % 2 === 0 ? 1 : -1);
          this.attempts++;
        } else {
          this.mode = 'autonomous';
          return {
            mode: this.mode,
            command: { forward: 0, yawRate: 0 },
            escaped: true,
            failed: false,
            label: 'Reverse succeeded',
          };
        }
      }
      return {
        mode: this.mode,
        command: { forward: -2.2, yawRate: 0 },
        escaped: false,
        failed: false,
        label: this.label(),
      };
    }

    // recoveryRotate: spin then nudge forward
    const yawError = wrapAngle(this.rotateTargetYaw - currentYaw);
    const yawRate = Math.sign(yawError) * Math.min(2.2, Math.abs(yawError) * 3);
    const facingOk = Math.abs(yawError) < 0.15;
    const forward = facingOk ? 1.8 : 0;

    if (this.stageElapsed >= this.rotateDuration) {
      if (stageStillStuck) {
        this.mode = 'help';
        return {
          mode: this.mode,
          command: { forward: 0, yawRate: 0 },
          escaped: false,
          failed: true,
          label: 'Recovery failed — help signal',
        };
      }
      this.mode = 'autonomous';
      return {
        mode: this.mode,
        command: { forward: 0, yawRate: 0 },
        escaped: true,
        failed: false,
        label: 'Rotate succeeded',
      };
    }

    return {
      mode: this.mode,
      command: { forward, yawRate },
      escaped: false,
      failed: false,
      label: this.label(),
    };
  }

  label(): string {
    switch (this.mode) {
      case 'idle':
        return 'Idle';
      case 'planning':
        return 'Planning route';
      case 'autonomous':
        return 'Autonomous navigation';
      case 'stuck':
        return 'Stuck detected';
      case 'recoveryRock':
        return 'Recovery: rocking';
      case 'recoveryReverse':
        return 'Recovery: hard reverse';
      case 'recoveryRotate':
        return 'Recovery: rotate & retry';
      case 'help':
        return 'Help signal — awaiting operator';
      case 'manual':
        return 'Manual XR / desktop control';
      default:
        return this.mode;
    }
  }

  isRecovery(): boolean {
    return (
      this.mode === 'recoveryRock' ||
      this.mode === 'recoveryReverse' ||
      this.mode === 'recoveryRotate'
    );
  }
}

function wrapAngle(a: number): number {
  while (a > Math.PI) a -= Math.PI * 2;
  while (a < -Math.PI) a += Math.PI * 2;
  return a;
}
