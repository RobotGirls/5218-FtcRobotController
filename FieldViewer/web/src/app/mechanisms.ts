import { sendMechanismsLive } from './api.js';
import type { MechKind, MechanismSettings } from './types.js';

/**
 * The Mechanisms card: power for each mechanism (written into the OpMode that Copy Java makes)
 * and default times for new mechanism steps. With "Send live to robot" on, changes also go to a
 * running FieldViewer-made OpMode. That toggle always starts off, so nothing is sent by accident.
 */

interface Spec {
  key: keyof MechanismSettings;
  group: string;
  label: string;
  min: number;
  max: number;
  step: number;
  unit: string;
  hint: string;
}

const SPECS: Spec[] = [
  { key: 'intakePower', group: 'Intake', label: 'Power', min: 0, max: 1, step: 0.05, unit: '',
    hint: 'Intake steps spin like B in the TeleOp, outtake steps like X, at this power.' },
  { key: 'intakeSeconds', group: 'Intake', label: 'Time (new steps)', min: 0, max: 6, step: 0.1, unit: 's',
    hint: 'How long a new intake step runs. Each step can change its own.' },
  { key: 'launcherPower', group: 'Launcher', label: 'Power', min: 0, max: 1, step: 0.05, unit: '',
    hint: 'Launcher power while it shoots or winds up.' },
  { key: 'shootSeconds', group: 'Launcher', label: 'Shoot time (new steps)', min: 0, max: 6, step: 0.1, unit: 's',
    hint: 'How long a new launcher step shoots for.' },
  { key: 'windUpSeconds', group: 'Launcher', label: 'Wind-up time', min: 0, max: 4, step: 0.1, unit: 's',
    hint: 'With wind-up on, the launcher starts during the drive to the point and shoots once it has spun this long.' },
  { key: 'turretPower', group: 'Turret', label: 'Power (placeholder)', min: -1, max: 1, step: 0.05, unit: '',
    hint: 'Placeholder: leave at 0 and turret steps just wait.' },
  { key: 'turretSeconds', group: 'Turret', label: 'Time (new steps)', min: 0, max: 6, step: 0.1, unit: 's',
    hint: 'How long a new turret step waits.' },
];

export const DEFAULT_MECHANISMS: MechanismSettings = {
  intakePower: 0.8,
  intakeSeconds: 2,
  launcherPower: 0.6,
  shootSeconds: 2,
  windUpSeconds: 1.5,
  turretPower: 0,
  turretSeconds: 1,
};

const STORAGE_KEY = 'fieldviewer.mechanisms.v1';

export class MechanismPanel {
  private values: MechanismSettings = { ...DEFAULT_MECHANISMS };
  private live = false;
  private liveTimer = 0;
  private readonly inputs = new Map<keyof MechanismSettings, { range: HTMLInputElement; number: HTMLInputElement }>();

  constructor(private readonly container: HTMLElement, private readonly status: HTMLElement,
              private readonly onChange: () => void) {
    this.load();
    this.build();
  }

  settings(): MechanismSettings {
    return { ...this.values };
  }

  /** The power part, as the backend and the robot want it. */
  powers(): { intakePower: number; launcherPower: number; windUpSeconds: number; turretPower: number } {
    const v = this.values;
    return { intakePower: v.intakePower, launcherPower: v.launcherPower, windUpSeconds: v.windUpSeconds, turretPower: v.turretPower };
  }

  /** How long a new step of this mechanism runs. */
  defaultSeconds(kind: MechKind): number {
    return kind === 'intake' ? this.values.intakeSeconds
      : kind === 'launcher' ? this.values.shootSeconds : this.values.turretSeconds;
  }

  /** Turns live sending on or off; turning it on sends the current values once. */
  setLive(on: boolean): void {
    this.live = on;
    this.setStatus(on ? 'Live: changes go to the robot' : 'Not sending to the robot');
    if (on) this.sendSoon(0);
  }

  reset(): void {
    this.values = { ...DEFAULT_MECHANISMS };
    this.save();
    this.refresh();
    this.changed();
  }

  private changed(): void {
    this.onChange();
    if (this.live) this.sendSoon(150);
  }

  private sendSoon(delay: number): void {
    window.clearTimeout(this.liveTimer);
    this.liveTimer = window.setTimeout(async () => {
      try {
        const result = await sendMechanismsLive(this.powers());
        this.setStatus(result.sent ? 'Live: sent to the robot' : `Live: not sent (${result.reason ?? 'unknown'})`);
      } catch (err) {
        this.setStatus(`Live: not sent (${(err as Error).message})`);
      }
    }, delay);
  }

  private setStatus(text: string): void {
    this.status.textContent = text;
  }

  private build(): void {
    this.container.replaceChildren();
    let group = '';
    for (const spec of SPECS) {
      if (spec.group !== group) {
        group = spec.group;
        const title = document.createElement('div');
        title.className = 'tune-group';
        title.textContent = group;
        this.container.append(title);
      }
      this.container.append(this.row(spec));
    }
    this.refresh();
    this.setStatus('Not sending to the robot');
  }

  private row(spec: Spec): HTMLElement {
    const row = document.createElement('label');
    row.className = 'tune-row';
    row.title = spec.hint;
    const name = document.createElement('span');
    name.className = 'tune-name';
    name.textContent = spec.label;
    const range = document.createElement('input');
    range.type = 'range';
    range.min = String(spec.min);
    range.max = String(spec.max);
    range.step = String(spec.step);
    const number = document.createElement('input');
    number.type = 'number';
    number.className = 'tune-number mono';
    number.step = String(spec.step);
    number.min = String(spec.min);
    number.max = String(spec.max);
    const unit = document.createElement('span');
    unit.className = 'tune-unit';
    unit.textContent = spec.unit;

    const set = (value: number) => {
      if (!Number.isFinite(value)) return;
      this.values[spec.key] = Math.min(spec.max, Math.max(spec.min, value));
      this.save();
      this.refresh();
      this.changed();
    };
    range.addEventListener('input', () => set(Number(range.value)));
    number.addEventListener('change', () => set(Number(number.value)));

    row.append(name, range, number, unit);
    this.inputs.set(spec.key, { range, number });
    return row;
  }

  private refresh(): void {
    for (const [key, input] of this.inputs) {
      const value = this.values[key];
      input.range.value = String(value);
      if (document.activeElement !== input.number) {
        input.number.value = String(Math.round(value * 100) / 100);
      }
    }
  }

  private load(): void {
    try {
      const saved = JSON.parse(localStorage.getItem(STORAGE_KEY) ?? 'null') as Partial<MechanismSettings> | null;
      if (!saved) return;
      for (const spec of SPECS) {
        const value = saved[spec.key];
        if (typeof value === 'number' && Number.isFinite(value)) this.values[spec.key] = value;
      }
    } catch {
      // storage unavailable or corrupt; start from the defaults
    }
  }

  private save(): void {
    try {
      localStorage.setItem(STORAGE_KEY, JSON.stringify(this.values));
    } catch {
      // not fatal, the values just won't be remembered
    }
  }
}
