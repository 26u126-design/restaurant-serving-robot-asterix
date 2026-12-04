import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import fs from 'node:fs';
import { createRequire } from 'node:module';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);

export const E2E_DIR = path.resolve(__dirname, '..');
export const REPO_ROOT = path.resolve(E2E_DIR, '..', '..');

export const ROBOT_STATES = Object.freeze([
  'idle',
  'delivering',
  'arrived',
  'waiting_for_pickup',
  'returning',
  'blocked',
  'failsafe',
]);

export const REFERENCE_PINS = Object.freeze({
  PWMA1: 25,
  PWMA2: 26,
  PWMB1: 32,
  PWMB2: 33,
  IR_LEFT: 34,
  IR_RIGHT: 35,
  TRIG_PIN: 18,
  ECHO_PIN: 19,
  TRAY_SWITCH: 23,
  BUZZER: 21,
  STATUS_LED: 2,
});

export const THRESHOLDS = Object.freeze({
  MARKER_DEBOUNCE_MS: 500,
  OBSTACLE_THRESHOLD_CM: 20.0,
  BLOCKED_WAIT_MS: 5000,
  PICKUP_TIMEOUT_MS: 20000,
  LINE_LOSS_FAILSAFE_MS: 1000,
  ARRIVED_DWELL_MS: 500,
  TURN_MIN_MS: 600,
  TURN_TIMEOUT_MS: 4500,
});

export const VALID_TABLES = Object.freeze([1, 2, 3]);
export const API_ROUTES = Object.freeze(['/api/status', '/api/order', '/api/reset']);

export function repoPath(...parts) {
  return path.join(REPO_ROOT, ...parts);
}

export function readRepoFile(...parts) {
  const relPath = parts.join('/');
  const fullPath = repoPath(...parts);
  if (!fs.existsSync(fullPath)) {
    return { exists: false, fullPath, relPath, content: '' };
  }
  const stat = fs.statSync(fullPath);
  if (!stat.isFile()) {
    return { exists: false, fullPath, relPath, content: '' };
  }
  return {
    exists: true,
    fullPath,
    relPath,
    content: fs.readFileSync(fullPath, 'utf8'),
  };
}

export function assertFileExists(...parts) {
  const info = readRepoFile(...parts);
  assert.ok(info.exists, `Missing required artifact: ${info.relPath} (${info.fullPath})`);
  return info;
}

export function findExternalCdnUrls(content) {
  const matches = [];
  const patterns = [
    /<script\b[^>]*\bsrc\s*=\s*["'](https?:\/\/[^"']+)["']/gi,
    /<link\b[^>]*\bhref\s*=\s*["'](https?:\/\/[^"']+)["']/gi,
    /@import\s+(?:url\()?["'](https?:\/\/[^"']+)["']/gi,
  ];
  for (const regex of patterns) {
    let m;
    while ((m = regex.exec(content)) !== null) {
      matches.push(m[1]);
    }
  }
  return matches;
}

function parseCppScalar(rawToken) {
  const cleaned = rawToken
    .replace(/\/\/.*$/, '')
    .replace(/\/\*[\s\S]*?\*\//g, '')
    .trim()
    .replace(/^["']|["']$/g, '');
  if (!cleaned) return undefined;
  const numMatch = cleaned.match(/^(-?(?:0x[0-9a-fA-F]+|\d+(?:\.\d+)?))(?:[uUlLfF]+)?$/);
  if (numMatch) {
    const raw = numMatch[1];
    return raw.startsWith('0x') || raw.startsWith('0X')
      ? Number.parseInt(raw, 16)
      : Number(raw);
  }
  if (cleaned === 'true') return true;
  if (cleaned === 'false') return false;
  return cleaned;
}

export function extractCppDefinesAndConsts(source) {
  const values = {};
  const stripped = source
    .replace(/\/\*[\s\S]*?\*\//g, '')
    .replace(/\/\/[^\r\n]*/g, '');

  const defineRegex = /^\s*#\s*define\s+([A-Za-z_][A-Za-z0-9_]*)\s+([^\r\n\\]+)/gm;
  let m;
  while ((m = defineRegex.exec(stripped)) !== null) {
    const val = parseCppScalar(m[2]);
    if (val !== undefined) {
      values[m[1]] = val;
    }
  }

  const constRegex =
    /(?:inline\s+)?(?:static\s+)?(?:constexpr|const)\s+[A-Za-z0-9_:<>\s\*&]+\s+([A-Za-z_][A-Za-z0-9_]*)\s*=\s*([^;]+);/g;
  while ((m = constRegex.exec(stripped)) !== null) {
    const val = parseCppScalar(m[2]);
    if (val !== undefined) {
      values[m[1]] = val;
    }
  }

  const fieldRegex =
    /(?:uint\d+_t|int\d+_t|float|double|bool|unsigned\s+long|int)\s+([A-Za-z_][A-Za-z0-9_]*)\s*=\s*([^;{}]+);/g;
  while ((m = fieldRegex.exec(stripped)) !== null) {
    const key = m[1];
    if (!(key in values)) {
      const val = parseCppScalar(m[2]);
      if (val !== undefined) {
        values[key] = val;
      }
    }
  }

  return values;
}

export function resolveCppConstant(map, aliases) {
  for (const name of aliases) {
    if (Object.prototype.hasOwnProperty.call(map, name)) {
      return map[name];
    }
  }
  const lowerMap = new Map(
    Object.entries(map).map(([k, v]) => [k.toLowerCase(), v])
  );
  for (const name of aliases) {
    const hit = lowerMap.get(name.toLowerCase());
    if (hit !== undefined) return hit;
  }
  return undefined;
}

export function collectFirmwareConstants() {
  const combined = {};
  for (const rel of [
    ['firmware', 'include', 'pins.h'],
    ['firmware', 'lib', 'robot_core', 'include', 'robot_types.h'],
    ['firmware', 'lib', 'robot_core', 'include', 'delivery_controller.h'],
  ]) {
    const file = readRepoFile(...rel);
    if (file.exists) {
      Object.assign(combined, extractCppDefinesAndConsts(file.content));
    }
  }
  return combined;
}

export function checkHalGpio3435InputOnly(halCppSource) {
  const hasPullupOn3435 =
    /pinMode\s*\(\s*(?:IR_LEFT|IR_RIGHT|34|35)\s*,\s*INPUT_PULLUP\s*\)/.test(
      halCppSource
    );
  const hasInputOnLeft =
    /pinMode\s*\(\s*(?:IR_LEFT|34)\s*,\s*INPUT\s*\)/.test(halCppSource);
  const hasInputOnRight =
    /pinMode\s*\(\s*(?:IR_RIGHT|35)\s*,\s*INPUT\s*\)/.test(halCppSource);
  return {
    ok: !hasPullupOn3435 && hasInputOnLeft && hasInputOnRight,
    hasPullupOn3435,
    hasInputOnLeft,
    hasInputOnRight,
  };
}

export function checkPulseInTimeoutGuard(halCppSource) {
  const callsPulseIn = /pulseIn\s*\(/.test(halCppSource);
  const handlesZero =
    /(?:duration|echoUs|pulseUs|pulse)\s*==\s*0|!\s*(?:duration|echoUs|pulseUs|pulse)|(?:duration|echoUs|pulseUs|pulse)\s*<=\s*0|400|999/.test(
      halCppSource
    );
  return {
    ok: callsPulseIn && handlesZero,
    callsPulseIn,
    handlesZero,
  };
}

export function checkNoBlockingLoopDelay(mainCppSource, halCppSource = '') {
  const loopMatch = mainCppSource.match(/void\s+loop\s*\(\s*\)\s*\{([\s\S]*)/);
  const loopBody = loopMatch ? loopMatch[1] : mainCppSource;
  const badMainDelay = /\bdelay\s*\(\s*(\d+)\s*\)/.exec(loopBody);
  const mainDelayMs = badMainDelay ? Number(badMainDelay[1]) : 0;
  const hasLargeHalDelay = /\bdelay\s*\(\s*(?:[1-9]\d{2,})\s*\)/.test(halCppSource);
  return {
    ok: mainDelayMs < 50 && !hasLargeHalDelay,
    mainDelayMs,
    hasLargeHalDelay,
  };
}

export function probeCompilerToolchain() {
  const candidates = [
    { name: 'arduino-cli', args: ['version'] },
    { name: 'pio', args: ['--version'] },
    { name: 'g++', args: ['--version'] },
    { name: 'clang++', args: ['--version'] },
  ];
  const found = [];
  for (const cand of candidates) {
    const res = spawnSync(cand.name, cand.args, {
      encoding: 'utf8',
      timeout: 4000,
      windowsHide: true,
    });
    if (!res.error && res.status === 0) {
      found.push({
        name: cand.name,
        version: (res.stdout || res.stderr || '').trim().split(/\r?\n/)[0],
      });
    }
  }
  return found;
}

export async function loadRobotFsm() {
  const info = assertFileExists('web', 'simulator', 'robot_fsm.js');
  const require = createRequire(import.meta.url);
  delete require.cache[require.resolve(info.fullPath)];
  const mod = require(info.fullPath);
  assert.ok(
    mod && typeof mod.DeliveryController === 'function',
    'web/simulator/robot_fsm.js must export DeliveryController'
  );
  return mod;
}

export function normalizeEnumName(val) {
  if (val === undefined || val === null) return '';
  return String(val).trim().toUpperCase();
}

export function createFsmHarness(fsmMod, configOverride = undefined) {
  const ctrl = new fsmMod.DeliveryController(configOverride);
  let lastOutput = {
    leftMotor: 0,
    rightMotor: 0,
    buzzerMode: 'NONE',
    ledMode: 'SOLID_IDLE',
  };

  function status() {
    if (typeof ctrl.getStatus === 'function') {
      return ctrl.getStatus();
    }
    return {
      state: ctrl.state,
      mode: ctrl.mode,
      targets: Array.isArray(ctrl.targets) ? [...ctrl.targets] : [],
      currentTargetIndex: ctrl.currentTargetIndex ?? 0,
      currentTarget: ctrl.currentTarget ?? 0,
      markersCrossed: ctrl.markersCrossed ?? 0,
      returnMarkersRemaining: ctrl.returnMarkersRemaining ?? 0,
      tripTimeMs: ctrl.tripTimeMs ?? 0,
      lastTripTimeMs: ctrl.lastTripTimeMs ?? 0,
      sensors: ctrl.lastSensors || {},
      timers: {
        blockedMs: ctrl.blockedMs ?? 0,
        pickupRemainingMs: ctrl.pickupRemainingMs ?? 0,
        lineLossMs: ctrl.lineLossMs ?? 0,
      },
      blockedBeepCount: ctrl.blockedBeepCount ?? 0,
      failsafeReason: ctrl.failsafeReason ?? '',
    };
  }

  function tick(inputs) {
    lastOutput = ctrl.tick(inputs);
    return lastOutput;
  }

  function advance(startMs, durationMs, stepMs, inputBuilder, stopOnState = null) {
    let t = startMs;
    const endMs = startMs + durationMs;
    const outputs = [];
    const stopSet = stopOnState ? new Set(Array.isArray(stopOnState) ? stopOnState : [stopOnState]) : null;
    while (t < endMs) {
      t = Math.min(endMs, t + stepMs);
      const raw = typeof inputBuilder === 'function' ? inputBuilder(t) : inputBuilder || {};
      lastOutput = ctrl.tick({
        irLeftBlack: true,
        irRightBlack: false,
        distanceCm: 120.0,
        trayReleased: false,
        ...raw,
        nowMs: t,
      });
      const st = status();
      outputs.push({ nowMs: t, out: lastOutput, status: st });
      if (stopSet && stopSet.has(st.state)) {
        break;
      }
    }
    return { endMs: t, lastOutput, status: status(), outputs };
  }

  function passMarker(
    startMs,
    {
      holdMs = 40,
      clearMs = 520,
      stepMs = 20,
      distanceCm = 120.0,
      trayReleased = false,
      stopStates = ['arrived', 'idle', 'failsafe'],
    } = {}
  ) {
    let cur = startMs;
    const blackRun = advance(
      cur,
      holdMs,
      stepMs,
      () => ({
        irLeftBlack: true,
        irRightBlack: true,
        distanceCm,
        trayReleased,
      }),
      stopStates
    );
    cur = blackRun.endMs;
    if (clearMs > 0 && !stopStates.includes(blackRun.status.state)) {
      const clearRun = advance(
        cur,
        clearMs,
        stepMs,
        () => ({
          irLeftBlack: true,
          irRightBlack: false,
          distanceCm,
          trayReleased,
        }),
        stopStates
      );
      cur = clearRun.endMs;
    }
    return { endMs: cur, lastOutput, status: status() };
  }

  return {
    ctrl,
    tick,
    status,
    advance,
    passMarker,
    get lastOutput() {
      return lastOutput;
    },
  };
}

export const VIRTUAL_CLOCK_INIT_SCRIPT = `
(() => {
  if (window.__E2E_CLOCK__) return;
  const origDateNow = Date.now.bind(Date);
  const origPerfNow = performance.now.bind(performance);
  const origSetTimeout = window.setTimeout.bind(window);
  const origClearTimeout = window.clearTimeout.bind(window);
  const origSetInterval = window.setInterval.bind(window);
  const origClearInterval = window.clearInterval.bind(window);
  const origRAF = window.requestAnimationFrame.bind(window);
  const origCAF = window.cancelAnimationFrame.bind(window);

  let virtualNow = 1000000;
  let perfNow = 0;
  let nextTimerId = 1;
  const timers = new Map();
  const rafQueue = new Map();

  Date.now = () => virtualNow;
  performance.now = () => perfNow;

  window.setTimeout = (fn, delay = 0, ...args) => {
    const id = nextTimerId++;
    const ms = Math.max(0, Number(delay) || 0);
    timers.set(id, {
      id,
      fn,
      args,
      triggerAt: perfNow + ms,
      interval: null,
    });
    return id;
  };

  window.clearTimeout = (id) => {
    timers.delete(id);
  };

  window.setInterval = (fn, delay = 0, ...args) => {
    const id = nextTimerId++;
    const ms = Math.max(1, Number(delay) || 1);
    timers.set(id, {
      id,
      fn,
      args,
      triggerAt: perfNow + ms,
      interval: ms,
    });
    return id;
  };

  window.clearInterval = (id) => {
    timers.delete(id);
  };

  window.requestAnimationFrame = (cb) => {
    const id = nextTimerId++;
    rafQueue.set(id, cb);
    return id;
  };

  window.cancelAnimationFrame = (id) => {
    rafQueue.delete(id);
  };

  function runStep(dtMs) {
    const step = Math.max(0, Number(dtMs) || 0);
    virtualNow += step;
    perfNow += step;

    const dueTimers = [];
    for (const entry of timers.values()) {
      if (entry.triggerAt <= perfNow) {
        dueTimers.push(entry);
      }
    }
    dueTimers.sort((a, b) => a.triggerAt - b.triggerAt || a.id - b.id);
    for (const entry of dueTimers) {
      if (!timers.has(entry.id)) continue;
      if (entry.interval !== null) {
        entry.triggerAt = perfNow + entry.interval;
      } else {
        timers.delete(entry.id);
      }
      if (typeof entry.fn === 'function') {
        entry.fn(...entry.args);
      }
    }

    const callbacks = [...rafQueue.entries()];
    rafQueue.clear();
    for (const [, cb] of callbacks) {
      cb(perfNow);
    }
  }

  window.__E2E_CLOCK__ = {
    now: () => perfNow,
    dateNow: () => virtualNow,
    advance(totalMs, stepMs = 20) {
      let remaining = Math.max(0, Number(totalMs) || 0);
      if (remaining === 0) {
        runStep(0);
        return perfNow;
      }
      const chunk = Math.max(1, Number(stepMs) || 20);
      while (remaining > 0) {
        const dt = Math.min(remaining, chunk);
        runStep(dt);
        remaining -= dt;
      }
      return perfNow;
    },
    origDateNow,
    origPerfNow,
    origSetTimeout,
    origClearTimeout,
    origSetInterval,
    origClearInterval,
    origRAF,
    origCAF,
  };
})();
`;

export const DOM_SPECS = {
  modeSingle: {
    testIds: ['mode-single'],
    ids: ['phone-mode-single', 'mode-single'],
    textPatterns: ['single order', 'single'],
    tags: ['button'],
  },
  modeTwo: {
    testIds: ['mode-two'],
    ids: ['phone-mode-two', 'mode-two'],
    textPatterns: ['two-order', 'two order', 'two'],
    tags: ['button'],
  },
  table1: {
    testIds: ['table-1'],
    ids: ['phone-table-1', 'table-1'],
    selectors: ['[data-table="1"]'],
    textPatterns: ['table 1'],
    tags: ['button'],
  },
  table2: {
    testIds: ['table-2'],
    ids: ['phone-table-2', 'table-2'],
    selectors: ['[data-table="2"]'],
    textPatterns: ['table 2'],
    tags: ['button'],
  },
  table3: {
    testIds: ['table-3'],
    ids: ['phone-table-3', 'table-3'],
    selectors: ['[data-table="3"]'],
    textPatterns: ['table 3'],
    tags: ['button'],
  },
  submitOrder: {
    testIds: ['submit-order'],
    ids: ['phone-submit-order', 'submit-order'],
    textPatterns: ['start delivery', 'submit order', 'submit', 'dispatch', 'send'],
    tags: ['button'],
  },
  resetBtn: {
    testIds: ['reset-robot', 'reset-btn', 'reset'],
    ids: ['phone-reset-robot', 'reset-robot', 'reset-btn'],
    textPatterns: ['reset / stop', 'reset'],
    tags: ['button'],
  },
  statusBadge: {
    testIds: ['robot-state', 'status-badge'],
    ids: ['phone-state-badge', 'robot-state', 'status-badge'],
    selectors: ['[data-state]', '.state-badge'],
  },
  tripTime: {
    testIds: ['trip-time'],
    ids: ['phone-trip-time', 'trip-time'],
  },
  tripTimeMs: {
    testIds: ['trip-time-ms'],
    ids: ['phone-trip-time-ms', 'trip-time-ms'],
  },
  lastTripTime: {
    testIds: ['last-trip-time'],
    ids: ['phone-last-trip-time', 'last-trip-time'],
  },
  lastTripTimeMs: {
    testIds: ['last-trip-time-ms'],
    ids: ['phone-last-trip-time-ms', 'last-trip-time-ms'],
  },
  errorBanner: {
    testIds: ['phone-error', 'error-banner'],
    ids: ['phone-error', 'error-banner'],
    selectors: ['[role="alert"]'],
  },
  activeMode: {
    testIds: ['active-mode'],
    ids: ['phone-active-mode'],
  },
  currentTarget: {
    testIds: ['current-target'],
    ids: ['phone-current-target'],
  },
  targetsList: {
    testIds: ['targets-list'],
    ids: ['phone-targets-list'],
  },
  markersCrossed: {
    testIds: ['markers-crossed'],
    ids: ['phone-markers-crossed'],
  },
  returnRemaining: {
    testIds: ['return-remaining'],
    ids: ['phone-return-remaining'],
  },
  pickupRemaining: {
    testIds: ['pickup-remaining'],
    ids: ['phone-pickup-remaining'],
  },
  sensorIrLeft: {
    testIds: ['sensor-ir-left'],
    ids: ['phone-ir-left'],
  },
  sensorIrRight: {
    testIds: ['sensor-ir-right'],
    ids: ['phone-ir-right'],
  },
  sensorDistance: {
    testIds: ['sensor-distance'],
    ids: ['phone-distance'],
  },
  sensorTray: {
    testIds: ['sensor-tray'],
    ids: ['phone-tray'],
  },
  sensorBuzzer: {
    testIds: ['sensor-buzzer'],
    ids: ['phone-buzzer'],
  },
  trackCanvas: {
    testIds: ['sim-canvas', 'track-canvas'],
    ids: ['sim-canvas', 'track-canvas'],
    selectors: ['canvas', 'svg'],
  },
  speedSelect: {
    testIds: ['sim-speed', 'speed-control'],
    ids: ['sim-speed', 'speed-control'],
    selectors: ['select'],
  },
  distanceSlider: {
    testIds: ['sim-distance-slider', 'distance-slider'],
    ids: ['sim-distance-slider', 'distance-slider'],
    selectors: ['input[type="range"]'],
  },
  distanceValue: {
    testIds: ['sim-distance-value', 'distance-value'],
    ids: ['sim-distance-value', 'distance-value'],
  },
  obstacleInject: {
    testIds: ['sim-obstacle-inject', 'obstacle-inject'],
    ids: ['sim-obstacle-inject', 'obstacle-inject'],
    textPatterns: ['inject obstacle', 'clear obstacle', 'obstacle'],
    tags: ['button'],
  },
  lineLossInject: {
    testIds: ['sim-line-loss', 'line-loss-inject'],
    ids: ['sim-line-loss', 'line-loss-inject'],
    textPatterns: ['inject line loss', 'clear line loss', 'line loss'],
    tags: ['button'],
  },
  trayToggle: {
    testIds: ['sim-tray-toggle', 'tray-toggle'],
    ids: ['sim-tray-toggle', 'tray-toggle'],
    textPatterns: ['tray:', 'tray switch', 'lift tray'],
    tags: ['button'],
  },
  playPause: {
    testIds: ['sim-play-pause', 'play-pause'],
    ids: ['sim-play-pause', 'play-pause'],
    textPatterns: ['pause', 'resume'],
    tags: ['button'],
  },
  motorsReadout: {
    testIds: ['sim-motors', 'motors-readout'],
    ids: ['sim-motors', 'motors-readout'],
  },
  eventLog: {
    testIds: ['sim-event-log', 'event-log'],
    ids: ['sim-event-log', 'event-log'],
  },
  phonePanel: {
    testIds: ['phone-panel'],
    ids: ['phone-root'],
    selectors: ['main'],
  },
  simulatorPanel: {
    testIds: ['simulator-panel'],
    ids: ['sim-root'],
  },
};

export async function findAndClickControl(session, spec) {
  const res = await session.eval((s) => {
    function locate(sp) {
      for (const tid of sp.testIds || []) {
        const el = document.querySelector(`[data-testid="${tid}"]`);
        if (el) return el;
      }
      for (const id of sp.ids || []) {
        const el = document.getElementById(id);
        if (el) return el;
      }
      for (const sel of sp.selectors || []) {
        const el = document.querySelector(sel);
        if (el) return el;
      }
      const tags = (sp.tags || ['button', '[role="button"]']).join(',');
      const candidates = [...document.querySelectorAll(tags)];
      for (const pat of sp.textPatterns || []) {
        const lower = pat.toLowerCase();
        const el = candidates.find((c) => {
          const txt = (c.textContent || c.getAttribute('aria-label') || '').trim().toLowerCase();
          return txt.includes(lower);
        });
        if (el) return el;
      }
      return null;
    }

    const el = locate(s);
    if (!el) return { found: false };
    if (typeof el.scrollIntoView === 'function') {
      el.scrollIntoView({ block: 'center', inline: 'center' });
    }
    const disabled = Boolean(el.disabled);
    const ariaPressed = el.getAttribute('aria-pressed');
    el.click();
    return {
      found: true,
      disabled,
      ariaPressedBefore: ariaPressed,
      ariaPressedAfter: el.getAttribute('aria-pressed'),
      text: (el.textContent || '').trim(),
    };
  }, spec);

  assert.ok(res?.found, `Could not locate control: ${JSON.stringify(spec)}`);
  return res;
}

export async function readControlInfo(session, spec) {
  return session.eval((s) => {
    function locate(sp) {
      for (const tid of sp.testIds || []) {
        const el = document.querySelector(`[data-testid="${tid}"]`);
        if (el) return el;
      }
      for (const id of sp.ids || []) {
        const el = document.getElementById(id);
        if (el) return el;
      }
      for (const sel of sp.selectors || []) {
        const el = document.querySelector(sel);
        if (el) return el;
      }
      const tags = (sp.tags || ['button', '[role="button"]']).join(',');
      const candidates = [...document.querySelectorAll(tags)];
      for (const pat of sp.textPatterns || []) {
        const lower = pat.toLowerCase();
        const el = candidates.find((c) => {
          const txt = (c.textContent || c.getAttribute('aria-label') || '').trim().toLowerCase();
          return txt.includes(lower);
        });
        if (el) return el;
      }
      return null;
    }

    const el = locate(s);
    if (!el) return { found: false };
    const rect = el.getBoundingClientRect();
    return {
      found: true,
      tagName: el.tagName.toLowerCase(),
      text: (el.textContent || '').trim(),
      value: 'value' in el ? String(el.value) : null,
      disabled: Boolean(el.disabled),
      hidden: Boolean(el.hidden),
      ariaPressed: el.getAttribute('aria-pressed'),
      dataset: { ...el.dataset },
      rect: { width: rect.width, height: rect.height },
    };
  }, spec);
}

export async function readPhoneTelemetry(session) {
  return session.eval((specs) => {
    function locate(sp) {
      for (const tid of sp.testIds || []) {
        const el = document.querySelector(`[data-testid="${tid}"]`);
        if (el) return el;
      }
      for (const id of sp.ids || []) {
        const el = document.getElementById(id);
        if (el) return el;
      }
      for (const sel of sp.selectors || []) {
        const el = document.querySelector(sel);
        if (el) return el;
      }
      return null;
    }
    const textOf = (sp) => {
      const el = locate(sp);
      return el ? (el.textContent || '').trim() : '';
    };
    const badge = locate(specs.statusBadge);
    const stateText = badge
      ? (badge.dataset?.state || badge.textContent || '').trim().toLowerCase()
      : '';
    const tripEl = locate(specs.tripTime);
    const lastEl = locate(specs.lastTripTime);
    const errEl = locate(specs.errorBanner);
    const distEl = locate(specs.sensorDistance);
    const trayEl = locate(specs.sensorTray);
    const targetEl = locate(specs.currentTarget);

    return {
      state: stateText,
      tripTimeText: tripEl ? (tripEl.textContent || '').trim() : '',
      tripTimeMs: tripEl?.dataset?.ms ? Number(tripEl.dataset.ms) : null,
      tripTimeMsText: textOf(specs.tripTimeMs),
      lastTripTimeText: lastEl ? (lastEl.textContent || '').trim() : '',
      lastTripTimeMs: lastEl?.dataset?.ms ? Number(lastEl.dataset.ms) : null,
      lastTripTimeMsText: textOf(specs.lastTripTimeMs),
      errorVisible: Boolean(errEl && !errEl.hidden && (errEl.textContent || '').trim().length > 0),
      errorText: errEl ? (errEl.textContent || '').trim() : '',
      activeMode: textOf(specs.activeMode),
      currentTargetText: targetEl ? (targetEl.textContent || '').trim() : '',
      currentTarget: targetEl?.dataset?.target ? Number(targetEl.dataset.target) : null,
      targetsList: textOf(specs.targetsList),
      markersCrossed: textOf(specs.markersCrossed),
      returnRemaining: textOf(specs.returnRemaining),
      pickupRemaining: textOf(specs.pickupRemaining),
      irLeftText: textOf(specs.sensorIrLeft),
      irRightText: textOf(specs.sensorIrRight),
      distanceText: distEl ? (distEl.textContent || '').trim() : '',
      distanceCm: distEl?.dataset?.cm ? Number(distEl.dataset.cm) : null,
      trayText: trayEl ? (trayEl.textContent || '').trim() : '',
      trayReleased: trayEl?.dataset?.released ? trayEl.dataset.released === 'true' : null,
      buzzerText: textOf(specs.sensorBuzzer),
    };
  }, DOM_SPECS);
}

export async function dispatchPhoneOrder(
  session,
  { mode = 'single', tables = [1], submit = true, waitReady = true } = {}
) {
  await findAndClickControl(session, mode === 'two' ? DOM_SPECS.modeTwo : DOM_SPECS.modeSingle);

  // Clear any pre-pressed tables first
  for (const t of [1, 2, 3]) {
    const info = await readControlInfo(session, DOM_SPECS[`table${t}`]);
    if (info.found && info.ariaPressed === 'true') {
      await findAndClickControl(session, DOM_SPECS[`table${t}`]);
    }
  }

  for (const t of tables) {
    await findAndClickControl(session, DOM_SPECS[`table${t}`]);
  }

  if (submit) {
    if (waitReady) {
      await session.waitFor(
        async () => {
          const info = await readControlInfo(session, DOM_SPECS.submitOrder);
          return info.found && !info.disabled;
        },
        { timeoutMs: 2500, intervalMs: 30, label: 'submit button enabled after initial status sync' }
      ).catch(() => {});
    }
    return findAndClickControl(session, DOM_SPECS.submitOrder);
  }
  return { submitted: false };
}

export async function setSimulatorSpeed(session, preferred = 10) {
  const res = await session.eval((spec, pref) => {
    let el = null;
    for (const tid of spec.testIds || []) {
      el = document.querySelector(`[data-testid="${tid}"]`);
      if (el) break;
    }
    if (!el) {
      for (const id of spec.ids || []) {
        el = document.getElementById(id);
        if (el) break;
      }
    }
    if (!el) return { found: false };
    const options = [...el.options].map((o) => ({
      value: o.value,
      num: Number(o.value),
    }));
    const valid = options.filter((o) => Number.isFinite(o.num) && o.num > 0);
    if (valid.length === 0) return { found: true, selected: el.value };
    valid.sort((a, b) => a.num - b.num);
    let chosen = valid.find((o) => o.num >= pref) || valid[valid.length - 1];
    el.value = chosen.value;
    el.dispatchEvent(new Event('input', { bubbles: true }));
    el.dispatchEvent(new Event('change', { bubbles: true }));
    return { found: true, selected: Number(el.value) };
  }, DOM_SPECS.speedSelect, preferred);

  assert.ok(res?.found, 'Could not find simulator speed selector');
  return res.selected;
}

export async function setSimulatorDistanceSlider(session, cm) {
  const res = await session.eval((spec, val) => {
    let el = null;
    for (const tid of spec.testIds || []) {
      el = document.querySelector(`[data-testid="${tid}"]`);
      if (el) break;
    }
    if (!el) {
      for (const id of spec.ids || []) {
        el = document.getElementById(id);
        if (el) break;
      }
    }
    if (!el) el = document.querySelector('input[type="range"]');
    if (!el) return { found: false };
    el.value = String(val);
    el.dispatchEvent(new Event('input', { bubbles: true }));
    el.dispatchEvent(new Event('change', { bubbles: true }));
    return { found: true, actualValue: Number(el.value), step: el.step || '1' };
  }, DOM_SPECS.distanceSlider, cm);

  assert.ok(res?.found, 'Could not find simulator distance slider');
  return res;
}

export async function getCanvasSignature(session) {
  return session.eval((spec) => {
    let canvas = null;
    for (const tid of spec.testIds || []) {
      canvas = document.querySelector(`[data-testid="${tid}"]`);
      if (canvas) break;
    }
    if (!canvas) canvas = document.querySelector('canvas');
    if (!canvas) return null;
    const rect = canvas.getBoundingClientRect();
    if (typeof canvas.toDataURL === 'function') {
      return {
        width: rect.width,
        height: rect.height,
        dataUrl: canvas.toDataURL('image/png'),
      };
    }
    return { width: rect.width, height: rect.height, dataUrl: '' };
  }, DOM_SPECS.trackCanvas);
}

export async function advanceVirtualClock(session, totalMs, stepMs = 20) {
  return session.eval(
    (ms, step) => {
      if (!window.__E2E_CLOCK__) {
        throw new Error('__E2E_CLOCK__ is not installed in page');
      }
      return window.__E2E_CLOCK__.advance(ms, step);
    },
    totalMs,
    stepMs
  );
}

export async function stepUntilState(session, targetStates, options = {}) {
  const {
    maxVirtualMs = 45000,
    chunkMs = 100,
    stepMs = 20,
    useVirtualClock = true,
  } = options;
  const targets = Array.isArray(targetStates) ? targetStates : [targetStates];

  if (useVirtualClock) {
    let elapsed = 0;
    let last = await readPhoneTelemetry(session);
    if (targets.includes(last.state)) return last;
    while (elapsed < maxVirtualMs) {
      await advanceVirtualClock(session, chunkMs, stepMs);
      elapsed += chunkMs;
      last = await readPhoneTelemetry(session);
      if (targets.includes(last.state)) {
        return last;
      }
    }
    throw new Error(
      `Timed out after ${maxVirtualMs}ms virtual time waiting for state in [${targets.join(', ')}]; last state=${last.state}`
    );
  }

  let lastObserved = null;
  const deadline = Date.now() + maxVirtualMs;
  while (Date.now() <= deadline) {
    lastObserved = await readPhoneTelemetry(session);
    if (targets.includes(lastObserved.state)) {
      return lastObserved;
    }
    await new Promise((r) => setTimeout(r, 40));
  }
  throw new Error(
    `Timed out after ${maxVirtualMs}ms real time waiting for state in [${targets.join(', ')}]; last state=${lastObserved?.state}`
  );
}
