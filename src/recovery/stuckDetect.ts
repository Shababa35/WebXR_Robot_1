export interface StuckSample {
  commanded: number;
  actualDisplacement: number;
  dt: number;
}

/**
 * Compares commanded wheel motion to actual world displacement.
 * High slip ratio over a short window => stuck.
 */
export class StuckDetector {
  private window: StuckSample[] = [];
  private readonly windowSec: number;
  private readonly slipThreshold: number;
  private readonly minCmd: number;

  constructor(windowSec = 0.9, slipThreshold = 0.78, minCmd = 0.35) {
    this.windowSec = windowSec;
    this.slipThreshold = slipThreshold;
    this.minCmd = minCmd;
  }

  reset(): void {
    this.window = [];
  }

  push(commanded: number, actualDisplacement: number, dt: number): boolean {
    this.window.push({ commanded, actualDisplacement, dt });
    let elapsed = 0;
    for (let i = this.window.length - 1; i >= 0; i--) {
      elapsed += this.window[i].dt;
      if (elapsed >= this.windowSec) {
        this.window = this.window.slice(i);
        break;
      }
    }
    return this.isStuck();
  }

  isStuck(): boolean {
    if (this.window.length < 3) return false;
    let cmdIntegral = 0;
    let dispIntegral = 0;
    let time = 0;
    for (const s of this.window) {
      cmdIntegral += Math.abs(s.commanded) * s.dt;
      dispIntegral += s.actualDisplacement;
      time += s.dt;
    }
    if (time < this.windowSec * 0.7) return false;
    if (cmdIntegral < this.minCmd * time) return false;
    const expected = cmdIntegral; // approx distance if traction=1
    if (expected < 0.05) return false;
    const slipRatio = 1 - Math.min(1, dispIntegral / expected);
    return slipRatio >= this.slipThreshold;
  }

  slipRatio(): number {
    let cmdIntegral = 0;
    let dispIntegral = 0;
    for (const s of this.window) {
      cmdIntegral += Math.abs(s.commanded) * s.dt;
      dispIntegral += s.actualDisplacement;
    }
    if (cmdIntegral < 1e-4) return 0;
    return 1 - Math.min(1, dispIntegral / cmdIntegral);
  }
}
