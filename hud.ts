import type { Metrics } from '../eval/metrics';
import type { RobotMode } from '../recovery/stateMachine';
import type { PlanMode } from '../navigation/planner';

const BADGE_CLASS: Record<string, string> = {
  idle: 'badge-idle',
  planning: 'badge-idle',
  autonomous: 'badge-auto',
  stuck: 'badge-recovery',
  recoveryRock: 'badge-recovery',
  recoveryReverse: 'badge-recovery',
  recoveryRotate: 'badge-recovery',
  help: 'badge-help',
  manual: 'badge-manual',
};

const ZONE_LABEL: Record<string, string> = {
  clear: 'cleared path',
  ice: 'icy surface',
  deepSnow: 'deep snow',
  obstacle: 'snow bank / obstacle',
};

export class HUD {
  private modeBadge = el('mode-badge');
  private stateText = el('state-text');
  private posText = el('pos-text');
  private message = el('message');
  private metricsText = el('metrics-text');
  private slipValue = el('slip-value');
  private hintText = el('hint-text');
  private zoneText = el('zone-text');
  private zoneDot = el('zone-dot');
  private btnHandover = el('btn-handover') as HTMLButtonElement;
  private btnTakeover = el('btn-takeover') as HTMLButtonElement;
  private btnTogglePlan = el('btn-toggle-plan') as HTMLButtonElement;

  setMode(mode: RobotMode): void {
    const label =
      mode === 'recoveryRock' || mode === 'recoveryReverse' || mode === 'recoveryRotate'
        ? 'Recovery'
        : mode.charAt(0).toUpperCase() + mode.slice(1);
    this.modeBadge.textContent = label;
    this.modeBadge.className = `badge ${BADGE_CLASS[mode] ?? 'badge-idle'}`;
    this.setHintForMode(mode);
  }

  setState(text: string): void {
    this.stateText.textContent = text;
  }

  setPosition(x: number, z: number, yaw: number, zone: string): void {
    this.posText.textContent = `x ${x.toFixed(1)}  ·  z ${z.toFixed(1)}  ·  ${((yaw * 180) / Math.PI).toFixed(0)}°`;
    this.zoneText.textContent = ZONE_LABEL[zone] ?? zone;
    this.zoneDot.className = `zone-dot ${zone}`;
  }

  setMessage(text: string, kind: '' | 'error' | 'ok' = ''): void {
    this.message.textContent = text;
    this.message.className = `msg${kind ? ' ' + kind : ''}`;
  }

  setSlipDisplay(v: number): void {
    this.slipValue.textContent = v.toFixed(2);
  }

  setPlanMode(mode: PlanMode): void {
    const label: Record<PlanMode, string> = {
      winter: 'Route: Winter A*',
      direct: 'Route: Shortest A*',
      straight: 'Route: Straight line (Ex. 5)',
    };
    this.btnTogglePlan.textContent = label[mode];
    this.btnTogglePlan.title = 'Click to switch planner';
  }

  setButtons(opts: { takeoverEnabled: boolean; handoverEnabled: boolean }): void {
    this.btnTakeover.disabled = !opts.takeoverEnabled;
    this.btnHandover.disabled = !opts.handoverEnabled;
  }

  setHint(html: string): void {
    this.hintText.innerHTML = html;
  }

  setHintForMode(mode: RobotMode): void {
    switch (mode) {
      case 'idle':
        this.setHint(
          '<strong>Next:</strong> Press Start Mission to plan a winter-safe route around risky zones.',
        );
        break;
      case 'autonomous':
      case 'planning':
        this.setHint(
          '<strong>Watch:</strong> Green = winter A*, orange = shortest A*, red = Exercise 5 straight line (drives into obstacles). Click the Route button to switch planner.',
        );
        break;
      case 'stuck':
      case 'recoveryRock':
      case 'recoveryReverse':
      case 'recoveryRotate':
        this.setHint(
          '<strong>Recovery:</strong> Rock → reverse → rotate. Lower slipperiness to see more escapes; keep it high to force a help signal.',
        );
        break;
      case 'help':
        this.setHint(
          '<strong>Next:</strong> Press Takeover (or Space). In VR, enter the session then use the thumbstick.',
        );
        break;
      case 'manual':
        this.setHint(
          '<strong>Drive:</strong> WASD / arrows, Q/E turn. <strong>Hold Shift</strong> (or half-push the thumbstick) for gentle throttle — full throttle digs the wheels in. Follow the cyan escape line along the packed tracks, then Confirm Handover (Enter).',
        );
        break;
      default:
        break;
    }
  }

  renderMetrics(metrics: Metrics, slipperiness: number): void {
    const s = metrics.state;
    const resp = metrics.takeoverResponseSec();
    const respStr =
      resp == null ? '—' : `${resp.toFixed(2)}s ${resp <= 10 ? '✓' : '(>10s)'}`;
    const avoid =
      s.directRiskyCrossings > 0
        ? `${(((s.directRiskyCrossings - s.winterRiskyCrossings) / s.directRiskyCrossings) * 100).toFixed(0)}% fewer`
        : '—';

    this.metricsText.innerHTML = `
      <div class="row"><span>Plan</span><span>${s.planningMode}</span></div>
      <div class="row"><span>Winter path</span><span>${s.winterPathLength.toFixed(1)} m · ${s.winterRiskyCrossings} risky</span></div>
      <div class="row"><span>Direct path</span><span>${s.directPathLength.toFixed(1)} m · ${s.directRiskyCrossings} risky</span></div>
      <div class="row"><span>Straight line (Ex. 5)</span><span>${s.straightPathLength.toFixed(1)} m · ${s.straightObstacleCrossings} obstacle cells</span></div>
      <div class="row"><span>A* nodes expanded</span><span>${s.winterExpanded}</span></div>
      <div class="row"><span>Map / replans</span><span>${s.mapMode} · ${s.replans} replans</span></div>
      <div class="row"><span>Max lidar pose error</span><span>${s.locErrorMax.toFixed(2)} m</span></div>
      <div class="row"><span>Zone avoidance</span><span>${avoid}</span></div>
      <div class="row"><span>Recovery</span><span>${s.recoverySuccesses}/${s.recoveryAttempts} (${(metrics.recoveryRate() * 100).toFixed(0)}%) @ ${slipperiness.toFixed(2)}</span></div>
      <div class="row"><span>Takeover</span><span>${respStr}</span></div>
      <div class="row"><span>Handover</span><span>${s.handoverBlocked} blocked · ${s.handoverAllowed} ok</span></div>
    `;
  }
}

function el(id: string): HTMLElement {
  const node = document.getElementById(id);
  if (!node) throw new Error(`Missing #${id}`);
  return node;
}

export function wireControls(handlers: {
  onStart: () => void;
  onTogglePlan: () => void;
  onForceStuck: () => void;
  onTakeover: () => void;
  onHandover: () => void;
  onReset: () => void;
  onSlip: (v: number) => void;
}): void {
  el('btn-start').addEventListener('click', handlers.onStart);
  el('btn-toggle-plan').addEventListener('click', handlers.onTogglePlan);
  el('btn-force-stuck').addEventListener('click', handlers.onForceStuck);
  el('btn-takeover').addEventListener('click', handlers.onTakeover);
  el('btn-handover').addEventListener('click', handlers.onHandover);
  el('btn-reset').addEventListener('click', handlers.onReset);
  const slider = el('slip-slider') as HTMLInputElement;
  slider.addEventListener('input', () => {
    handlers.onSlip(Number(slider.value) / 100);
  });
}
