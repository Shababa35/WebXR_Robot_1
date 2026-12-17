import type { PlanMode } from '../navigation/planner';

export interface MetricsState {
  winterPathLength: number;
  directPathLength: number;
  winterRiskyCrossings: number;
  directRiskyCrossings: number;
  straightPathLength: number;
  straightObstacleCrossings: number;
  winterExpanded: number;
  recoveryAttempts: number;
  recoverySuccesses: number;
  takeoverRequestTime: number | null;
  takeoverControlTime: number | null;
  handoverBlocked: number;
  handoverAllowed: number;
  planningMode: PlanMode;
  mapMode: 'known' | 'unknown';
  replans: number;
  locErrorMax: number;
}

export class Metrics {
  state: MetricsState = {
    winterPathLength: 0,
    directPathLength: 0,
    winterRiskyCrossings: 0,
    directRiskyCrossings: 0,
    straightPathLength: 0,
    straightObstacleCrossings: 0,
    winterExpanded: 0,
    recoveryAttempts: 0,
    recoverySuccesses: 0,
    takeoverRequestTime: null,
    takeoverControlTime: null,
    handoverBlocked: 0,
    handoverAllowed: 0,
    planningMode: 'winter',
    mapMode: 'known',
    replans: 0,
    locErrorMax: 0,
  };

  resetSession(): void {
    this.state.takeoverRequestTime = null;
    this.state.takeoverControlTime = null;
  }

  resetAll(): void {
    this.state = {
      winterPathLength: 0,
      directPathLength: 0,
      winterRiskyCrossings: 0,
      directRiskyCrossings: 0,
      straightPathLength: 0,
      straightObstacleCrossings: 0,
      winterExpanded: 0,
      recoveryAttempts: 0,
      recoverySuccesses: 0,
      takeoverRequestTime: null,
      takeoverControlTime: null,
      handoverBlocked: 0,
      handoverAllowed: 0,
      planningMode: 'winter',
      mapMode: this.state.mapMode,
      replans: 0,
      locErrorMax: 0,
    };
  }

  recordPlans(
    winter: { length: number; riskyCrossings: number; expanded?: number } | null,
    direct: { length: number; riskyCrossings: number } | null,
    straight?: { length: number; obstacleCrossings: number } | null,
  ): void {
    if (winter) {
      this.state.winterPathLength = winter.length;
      this.state.winterRiskyCrossings = winter.riskyCrossings;
      this.state.winterExpanded = winter.expanded ?? 0;
    }
    if (straight) {
      this.state.straightPathLength = straight.length;
      this.state.straightObstacleCrossings = straight.obstacleCrossings;
    }
    if (direct) {
      this.state.directPathLength = direct.length;
      this.state.directRiskyCrossings = direct.riskyCrossings;
    }
  }

  markRecoveryAttempt(): void {
    this.state.recoveryAttempts++;
  }

  markRecoverySuccess(): void {
    this.state.recoverySuccesses++;
  }

  markTakeoverRequested(now: number): void {
    if (this.state.takeoverRequestTime == null) {
      this.state.takeoverRequestTime = now;
      this.state.takeoverControlTime = null;
    }
  }

  markFirstManualCommand(now: number): void {
    if (this.state.takeoverRequestTime != null && this.state.takeoverControlTime == null) {
      this.state.takeoverControlTime = now;
    }
  }

  takeoverResponseSec(): number | null {
    const a = this.state.takeoverRequestTime;
    const b = this.state.takeoverControlTime;
    if (a == null || b == null) return null;
    return (b - a) / 1000;
  }

  recoveryRate(): number {
    if (this.state.recoveryAttempts === 0) return 0;
    return this.state.recoverySuccesses / this.state.recoveryAttempts;
  }
}
