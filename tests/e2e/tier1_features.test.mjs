import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';
import { after, before, describe, it } from 'node:test';
import { EdgeBrowser } from './lib/cdp_client.mjs';
import {
  advanceVirtualClock,
  assertFileExists,
  checkHalGpio3435InputOnly,
  checkNoBlockingLoopDelay,
  checkPulseInTimeoutGuard,
  collectFirmwareConstants,
  createFsmHarness,
  dispatchPhoneOrder,
  DOM_SPECS,
  findAndClickControl,
  findExternalCdnUrls,
  getCanvasSignature,
  loadRobotFsm,
  normalizeEnumName,
  probeCompilerToolchain,
  readControlInfo,
  readPhoneTelemetry,
  readRepoFile,
  REFERENCE_PINS,
  REPO_ROOT,
  repoPath,
  resolveCppConstant,
  ROBOT_STATES,
  setSimulatorDistanceSlider,
  setSimulatorSpeed,
  stepUntilState,
  THRESHOLDS,
  VIRTUAL_CLOCK_INIT_SCRIPT,
} from './lib/contracts.mjs';
import {
  ContractApiState,
  createContractApiHandler,
  startStaticServer,
} from './lib/static_server.mjs';

let sharedBrowser = null;

async function getBrowser() {
  if (!sharedBrowser) {
    sharedBrowser = await EdgeBrowser.launch();
  }
  return sharedBrowser;
}

async function completeDeliveryToReturning(h, startMs, targetTables, { trayLift = true } = {}) {
  let t = startMs;
  const maxTable = Math.max(...targetTables);
  // Leave Kitchen marker
  t = h.advance(t, 120, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;

  for (let idx = 0; idx < targetTables.length; idx++) {
    const tgt = targetTables[idx];
    while (h.status().markersCrossed < tgt) {
      t = h.passMarker(t, { holdMs: 520, clearMs: 140 }).endMs;
      if (h.status().state === 'arrived') break;
    }
    assert.equal(h.status().state, 'arrived');
    t = h.advance(t, THRESHOLDS.ARRIVED_DWELL_MS, 20, () => ({
      irLeftBlack: true,
      irRightBlack: true,
    })).endMs;
    assert.equal(h.status().state, 'waiting_for_pickup');
    if (trayLift) {
      t = h.advance(t, 40, 20, () => ({
        irLeftBlack: true,
        irRightBlack: true,
        trayReleased: true,
      })).endMs;
    } else {
      t = h.advance(t, THRESHOLDS.PICKUP_TIMEOUT_MS, 20, () => ({
        irLeftBlack: true,
        irRightBlack: true,
        trayReleased: false,
      })).endMs;
    }
  }

  assert.equal(h.status().state, 'returning');
  assert.equal(h.status().returnMarkersRemaining, maxTable);
  return t;
}

async function finishReturnToIdle(h, startMs) {
  let t = startMs;
  // Turnaround phase (>= TURN_MIN_MS)
  t = h.advance(t, THRESHOLDS.TURN_MIN_MS + 40, 20, () => ({
    irLeftBlack: true,
    irRightBlack: false,
  })).endMs;

  while (h.status().state === 'returning') {
    t = h.passMarker(t, { holdMs: 520, clearMs: 140 }).endMs;
  }
  return t;
}

describe('Tier 1 — Core Feature Coverage (F1–F17)', () => {
  before(async () => {
    // Browser launched lazily when first browser test executes
  });

  after(async () => {
    if (sharedBrowser) {
      await sharedBrowser.close();
      sharedBrowser = null;
    }
  });

  describe('F1: Reference GPIO & Pin Config', () => {
    it('T1-F01-01: pins.h exists and defines motor driver GPIOs (25, 26, 32, 33)', () => {
      const pinsFile = assertFileExists('firmware', 'include', 'pins.h');
      const map = collectFirmwareConstants();
      for (const key of ['PWMA1', 'PWMA2', 'PWMB1', 'PWMB2']) {
        assert.equal(
          resolveCppConstant(map, [key, `PIN_${key}`]),
          REFERENCE_PINS[key],
          `Expected ${key}=${REFERENCE_PINS[key]} in ${pinsFile.relPath}`
        );
      }
    });

    it('T1-F01-02: pins.h defines IR, HC-SR04, Tray, Buzzer, and Status LED GPIOs', () => {
      assertFileExists('firmware', 'include', 'pins.h');
      const map = collectFirmwareConstants();
      for (const key of [
        'IR_LEFT',
        'IR_RIGHT',
        'TRIG_PIN',
        'ECHO_PIN',
        'TRAY_SWITCH',
        'BUZZER',
        'STATUS_LED',
      ]) {
        assert.equal(
          resolveCppConstant(map, [key, `PIN_${key}`]),
          REFERENCE_PINS[key],
          `Expected ${key}=${REFERENCE_PINS[key]}`
        );
      }
    });

    it('T1-F01-03: Firmware headers define core timing & distance thresholds', () => {
      assertFileExists('firmware', 'include', 'pins.h');
      assertFileExists('firmware', 'lib', 'robot_core', 'include', 'robot_types.h');
      const map = collectFirmwareConstants();
      assert.equal(resolveCppConstant(map, ['MARKER_DEBOUNCE_MS', 'markerDebounceMs']), 500);
      assert.equal(resolveCppConstant(map, ['OBSTACLE_THRESHOLD_CM', 'obstacleThresholdCm']), 20);
      assert.equal(resolveCppConstant(map, ['BLOCKED_WAIT_MS', 'blockedWaitMs']), 5000);
      assert.equal(resolveCppConstant(map, ['PICKUP_TIMEOUT_MS', 'pickupTimeoutMs']), 20000);
      assert.equal(resolveCppConstant(map, ['LINE_LOSS_FAILSAFE_MS', 'lineLossFailsafeMs']), 1000);
    });

    it('T1-F01-04: Firmware headers define ARRIVED dwell & turnaround timing defaults', () => {
      assertFileExists('firmware', 'lib', 'robot_core', 'include', 'robot_types.h');
      const map = collectFirmwareConstants();
      assert.equal(resolveCppConstant(map, ['ARRIVED_DWELL_MS', 'arrivedDwellMs']), 500);
      assert.equal(resolveCppConstant(map, ['TURN_MIN_MS', 'turnMinMs']), 600);
      assert.equal(resolveCppConstant(map, ['TURN_TIMEOUT_MS', 'turnTimeoutMs']), 4500);
    });

    it('T1-F01-05: All 11 GPIOs are distinct and IR sensors use input-only GPIOs 34/35', () => {
      assertFileExists('firmware', 'include', 'pins.h');
      const map = collectFirmwareConstants();
      const values = Object.keys(REFERENCE_PINS).map((k) =>
        resolveCppConstant(map, [k, `PIN_${k}`])
      );
      assert.equal(new Set(values).size, 11, `Expected 11 distinct GPIO numbers, got ${values}`);
      assert.equal(resolveCppConstant(map, ['IR_LEFT']), 34);
      assert.equal(resolveCppConstant(map, ['IR_RIGHT']), 35);
    });
  });

  describe('F2: L9110S 2WD Motor Driver Contract', () => {
    it('T1-F02-01: hal_esp32.h/.cpp exist with Arduino-ESP32 v2 & v3 LEDC support', () => {
      assertFileExists('firmware', 'include', 'hal_esp32.h');
      const hal = assertFileExists('firmware', 'src', 'hal_esp32.cpp');
      assert.match(hal.content, /ledcAttach\b/, 'Expected ESP32 Arduino v3 ledcAttach');
      assert.match(hal.content, /ledcSetup\b/, 'Expected ESP32 Arduino v2 ledcSetup');
      assert.match(hal.content, /ledcAttachPin\b/, 'Expected ESP32 Arduino v2 ledcAttachPin');
    });

    it('T1-F02-02: FSM drives forward motors within [-255, 255] in DELIVERING', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      assert.equal(h.ctrl.startSingleOrder(1, 0), true);
      const out = h.tick({ nowMs: 20, irLeftBlack: true, irRightBlack: false, distanceCm: 120, trayReleased: false });
      assert.ok(out.leftMotor > 0 && out.rightMotor > 0, `Expected forward drive, got ${JSON.stringify(out)}`);
      assert.ok(out.leftMotor <= 255 && out.rightMotor <= 255);
    });

    it('T1-F02-03: FSM commands (0, 0) motors in IDLE, ARRIVED, and WAITING_FOR_PICKUP', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      let out = h.tick({ nowMs: 20, irLeftBlack: false, irRightBlack: false, distanceCm: 120, trayReleased: false });
      assert.deepEqual([out.leftMotor, out.rightMotor], [0, 0]);

      h.ctrl.startSingleOrder(1, 100);
      let t = h.advance(100, 100, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
      t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
      assert.equal(h.status().state, 'arrived');
      assert.deepEqual([h.lastOutput.leftMotor, h.lastOutput.rightMotor], [0, 0]);

      t = h.advance(t, THRESHOLDS.ARRIVED_DWELL_MS, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      assert.equal(h.status().state, 'waiting_for_pickup');
      assert.deepEqual([h.lastOutput.leftMotor, h.lastOutput.rightMotor], [0, 0]);
    });

    it('T1-F02-04: FSM commands (0, 0) motors in BLOCKED and FAILSAFE', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      h.advance(0, 100, 20, () => ({ irLeftBlack: true, irRightBlack: false }));
      const blockedOut = h.tick({ nowMs: 120, irLeftBlack: true, irRightBlack: false, distanceCm: 10, trayReleased: false });
      assert.equal(h.status().state, 'blocked');
      assert.deepEqual([blockedOut.leftMotor, blockedOut.rightMotor], [0, 0]);

      h.ctrl.reset(200);
      h.ctrl.startSingleOrder(1, 200);
      const fsRun = h.advance(200, 1100, 20, () => ({ irLeftBlack: false, irRightBlack: false, distanceCm: 120 }));
      assert.equal(fsRun.status.state, 'failsafe');
      assert.deepEqual([fsRun.lastOutput.leftMotor, fsRun.lastOutput.rightMotor], [0, 0]);
    });

    it('T1-F02-05: FSM commands bounded differential/pivot turnaround during RETURNING start', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = await completeDeliveryToReturning(h, 0, [1], { trayLift: true });
      const turnOut = h.tick({ nowMs: t + 20, irLeftBlack: false, irRightBlack: false, distanceCm: 120, trayReleased: false });
      assert.equal(h.status().state, 'returning');
      assert.ok(
        turnOut.leftMotor !== 0 || turnOut.rightMotor !== 0,
        `Expected active turnaround motor output, got ${JSON.stringify(turnOut)}`
      );
      assert.ok(turnOut.leftMotor >= -255 && turnOut.leftMotor <= 255);
      assert.ok(turnOut.rightMotor >= -255 && turnOut.rightMotor <= 255);
      assert.notEqual(Math.sign(turnOut.leftMotor), Math.sign(turnOut.rightMotor));
    });
  });

  describe('F3: Dual IR Line Sensor Contract', () => {
    it('T1-F03-01: hal_esp32.cpp configures GPIO 34/35 as INPUT (never INPUT_PULLUP)', () => {
      const hal = assertFileExists('firmware', 'src', 'hal_esp32.cpp');
      const res = checkHalGpio3435InputOnly(hal.content);
      assert.ok(res.ok, `GPIO 34/35 pinMode violation: ${JSON.stringify(res)}`);
    });

    it('T1-F03-02: Firmware defines configurable IR_BLACK_LEVEL polarity used by HAL', () => {
      const pins = assertFileExists('firmware', 'include', 'pins.h');
      const hal = assertFileExists('firmware', 'src', 'hal_esp32.cpp');
      const map = collectFirmwareConstants();
      assert.notEqual(resolveCppConstant(map, ['IR_BLACK_LEVEL']), undefined, 'IR_BLACK_LEVEL missing in pins.h');
      assert.match(hal.content, /IR_BLACK_LEVEL/);
    });

    it('T1-F03-03: Centered line input keeps lineLossMs=0 and moves forward', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(2, 0);
      const run = h.advance(0, 300, 20, () => ({ irLeftBlack: true, irRightBlack: false }));
      assert.equal(run.status.state, 'delivering');
      assert.equal(run.status.timers.lineLossMs, 0);
      assert.ok(run.lastOutput.leftMotor > 0 && run.lastOutput.rightMotor > 0);
    });

    it('T1-F03-04: FSM telemetry exposes sensors.irLeftBlack and sensors.irRightBlack booleans', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.tick({ nowMs: 20, irLeftBlack: true, irRightBlack: false, distanceCm: 100, trayReleased: false });
      const st = h.status();
      assert.equal(typeof st.sensors.irLeftBlack, 'boolean');
      assert.equal(typeof st.sensors.irRightBlack, 'boolean');
      assert.equal(st.sensors.irLeftBlack, true);
      assert.equal(st.sensors.irRightBlack, false);
    });

    it('T1-F03-05: Simulator UI in Edge CDP displays IR left/right sensor telemetry', async () => {
      assertFileExists('web', 'simulator', 'index.html');
      const server = await startStaticServer({ repoRoot: REPO_ROOT });
      const browser = await getBrowser();
      const page = await browser.newPage(server.simulatorUrl);
      try {
        assert.equal(page.documentStatus, 200, 'Expected HTTP 200 for /simulator/');
        const tel = await readPhoneTelemetry(page);
        assert.ok(tel.irLeftText.length > 0, 'Expected IR Left sensor indicator text');
        assert.ok(tel.irRightText.length > 0, 'Expected IR Right sensor indicator text');
        page.assertNoRuntimeErrors();
      } finally {
        await page.close();
        await server.close();
      }
    });
  });

  describe('F4: HC-SR04 Ultrasonic Contract', () => {
    it('T1-F04-01: hal_esp32.cpp configures TRIG_PIN 10us pulse, ECHO_PIN INPUT, and >= 60ms ping interval', () => {
      const hal = assertFileExists('firmware', 'src', 'hal_esp32.cpp');
      assert.match(hal.content, /pinMode\s*\(\s*(?:TRIG_PIN|18)\s*,\s*OUTPUT\s*\)/);
      assert.match(hal.content, /pinMode\s*\(\s*(?:ECHO_PIN|19)\s*,\s*INPUT\s*\)/);
      assert.match(hal.content, /delayMicroseconds\s*\(\s*10\s*\)/);
      assert.match(hal.content, /60/);
    });

    it('T1-F04-02: hal_esp32.cpp safely handles pulseIn == 0 as out-of-range', () => {
      const hal = assertFileExists('firmware', 'src', 'hal_esp32.cpp');
      const guard = checkPulseInTimeoutGuard(hal.content);
      assert.ok(guard.ok, `Missing pulseIn==0 timeout guard: ${JSON.stringify(guard)}`);
    });

    it('T1-F04-03: Clear path distance (120.0 cm) keeps robot DELIVERING', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      const run = h.advance(0, 200, 20, () => ({ distanceCm: 120.0 }));
      assert.equal(run.status.state, 'delivering');
      assert.ok(run.lastOutput.leftMotor > 0);
    });

    it('T1-F04-04: Obstacle < 20 cm (12.0 cm) immediately transitions DELIVERING -> BLOCKED', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      h.advance(0, 100, 20);
      const out = h.tick({ nowMs: 120, irLeftBlack: true, irRightBlack: false, distanceCm: 12.0, trayReleased: false });
      assert.equal(h.status().state, 'blocked');
      assert.deepEqual([out.leftMotor, out.rightMotor], [0, 0]);
    });

    it('T1-F04-05: Simulator obstacle slider/inject (< 20 cm) triggers blocked in Edge CDP', async () => {
      assertFileExists('web', 'simulator', 'index.html');
      const server = await startStaticServer({ repoRoot: REPO_ROOT });
      const browser = await getBrowser();
      const page = await browser.newPage(server.simulatorUrl, { initScript: VIRTUAL_CLOCK_INIT_SCRIPT });
      try {
        assert.equal(page.documentStatus, 200);
        await setSimulatorSpeed(page, 10);
        await dispatchPhoneOrder(page, { mode: 'single', tables: [2], submit: true });
        await advanceVirtualClock(page, 100, 20);
        await setSimulatorDistanceSlider(page, 12);
        await advanceVirtualClock(page, 60, 20);
        const tel = await readPhoneTelemetry(page);
        assert.equal(tel.state, 'blocked');
        page.assertNoRuntimeErrors();
      } finally {
        await page.close();
        await server.close();
      }
    });
  });

  describe('F5: Tray Push Switch Contract', () => {
    it('T1-F05-01: hal_esp32.cpp configures TRAY_SWITCH as INPUT_PULLUP with ~50ms debounce', () => {
      const hal = assertFileExists('firmware', 'src', 'hal_esp32.cpp');
      assert.match(hal.content, /pinMode\s*\(\s*(?:TRAY_SWITCH|23)\s*,\s*INPUT_PULLUP\s*\)/);
      assert.match(hal.content, /50/);
    });

    it('T1-F05-02: Loaded tray (trayReleased=false) waits in WAITING_FOR_PICKUP and counts down', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
      t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
      t = h.advance(t, THRESHOLDS.ARRIVED_DWELL_MS, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      assert.equal(h.status().state, 'waiting_for_pickup');
      const waitRun = h.advance(t, 5000, 100, () => ({ irLeftBlack: true, irRightBlack: true, trayReleased: false }));
      assert.equal(waitRun.status.state, 'waiting_for_pickup');
      assert.equal(waitRun.status.timers.pickupRemainingMs, 15000);
    });

    it('T1-F05-03: Lifted tray (trayReleased=true) completes pickup immediately', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
      t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
      t = h.advance(t, THRESHOLDS.ARRIVED_DWELL_MS, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      h.tick({ nowMs: t + 20, irLeftBlack: true, irRightBlack: true, distanceCm: 120, trayReleased: true });
      assert.equal(h.status().state, 'returning');
    });

    it('T1-F05-04: FSM telemetry exposes sensors.trayReleased accurately', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.tick({ nowMs: 20, irLeftBlack: false, irRightBlack: false, distanceCm: 120, trayReleased: false });
      assert.equal(h.status().sensors.trayReleased, false);
      h.tick({ nowMs: 40, irLeftBlack: false, irRightBlack: false, distanceCm: 120, trayReleased: true });
      assert.equal(h.status().sensors.trayReleased, true);
    });

    it('T1-F05-05: Simulator tray toggle in Edge CDP completes waiting_for_pickup', async () => {
      assertFileExists('web', 'simulator', 'index.html');
      const server = await startStaticServer({ repoRoot: REPO_ROOT });
      const browser = await getBrowser();
      const page = await browser.newPage(server.simulatorUrl, { initScript: VIRTUAL_CLOCK_INIT_SCRIPT });
      try {
        assert.equal(page.documentStatus, 200);
        await setSimulatorSpeed(page, 10);
        await dispatchPhoneOrder(page, { mode: 'single', tables: [1], submit: true });
        await stepUntilState(page, 'waiting_for_pickup', { maxVirtualMs: 30000, chunkMs: 60 });
        await findAndClickControl(page, DOM_SPECS.trayToggle);
        await advanceVirtualClock(page, 100, 20);
        const tel = await readPhoneTelemetry(page);
        assert.ok(
          tel.state === 'returning' || tel.state === 'idle',
          `Expected returning/idle after tray lift, got ${tel.state}`
        );
        page.assertNoRuntimeErrors();
      } finally {
        await page.close();
        await server.close();
      }
    });
  });

  describe('F6: Buzzer & Status LED Contract', () => {
    it('T1-F06-01: main.cpp and hal_esp32.cpp drive BUZZER/STATUS_LED non-blockingly without long delay()', () => {
      const main = assertFileExists('firmware', 'src', 'main.cpp');
      const hal = assertFileExists('firmware', 'src', 'hal_esp32.cpp');
      assert.match(main.content, /millis\s*\(/);
      const check = checkNoBlockingLoopDelay(main.content, hal.content);
      assert.ok(check.ok, `Blocking delay found in firmware loop/HAL: ${JSON.stringify(check)}`);
    });

    it('T1-F06-02: IDLE outputs SOLID_IDLE LED and NONE buzzer', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      const out = h.tick({ nowMs: 20, irLeftBlack: false, irRightBlack: false, distanceCm: 120, trayReleased: false });
      assert.equal(normalizeEnumName(out.ledMode), 'SOLID_IDLE');
      assert.equal(normalizeEnumName(out.buzzerMode), 'NONE');
    });

    it('T1-F06-03: ARRIVED outputs ARRIVED_CHIME and WAITING_FOR_PICKUP outputs DOUBLE_BLINK_WAIT', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
      t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
      assert.equal(h.status().state, 'arrived');
      assert.equal(normalizeEnumName(h.lastOutput.buzzerMode), 'ARRIVED_CHIME');
      t = h.advance(t, THRESHOLDS.ARRIVED_DWELL_MS, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      assert.equal(h.status().state, 'waiting_for_pickup');
      assert.equal(normalizeEnumName(h.lastOutput.ledMode), 'DOUBLE_BLINK_WAIT');
    });

    it('T1-F06-04: BLOCKED triggers EXCUSE_ME beep and increments blockedBeepCount at 5000ms', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
      const run = h.advance(t, 5020, 20, () => ({ irLeftBlack: true, irRightBlack: false, distanceCm: 10 }));
      assert.equal(run.status.state, 'blocked');
      assert.equal(run.status.blockedBeepCount, 1);
      assert.equal(normalizeEnumName(run.lastOutput.buzzerMode), 'EXCUSE_ME');
    });

    it('T1-F06-05: FAILSAFE outputs FAILSAFE_ALERT buzzer and FAST_BLINK_ALERT LED', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      const run = h.advance(0, 1050, 20, () => ({ irLeftBlack: false, irRightBlack: false, distanceCm: 120 }));
      assert.equal(run.status.state, 'failsafe');
      assert.equal(normalizeEnumName(run.lastOutput.buzzerMode), 'FAILSAFE_ALERT');
      assert.equal(normalizeEnumName(run.lastOutput.ledMode), 'FAST_BLINK_ALERT');
    });
  });

  describe('F7: Differential Line Following', () => {
    it('T1-F07-01: Straight balanced motion on centered track', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      const out = h.tick({ nowMs: 20, irLeftBlack: true, irRightBlack: true, distanceCm: 120, trayReleased: false });
      assert.ok(out.leftMotor > 0 && out.rightMotor > 0);
      assert.equal(out.leftMotor, out.rightMotor);
    });

    it('T1-F07-02: Left sensor black steers left (leftMotor < rightMotor)', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      const out = h.tick({ nowMs: 20, irLeftBlack: true, irRightBlack: false, distanceCm: 120, trayReleased: false });
      assert.ok(out.leftMotor < out.rightMotor, `Expected leftMotor < rightMotor, got ${JSON.stringify(out)}`);
    });

    it('T1-F07-03: Right sensor black steers right (rightMotor < leftMotor)', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      const out = h.tick({ nowMs: 20, irLeftBlack: false, irRightBlack: true, distanceCm: 120, trayReleased: false });
      assert.ok(out.rightMotor < out.leftMotor, `Expected rightMotor < leftMotor, got ${JSON.stringify(out)}`);
    });

    it('T1-F07-04: Differential steering remains active during RETURNING', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(2, 0);
      let t = await completeDeliveryToReturning(h, 0, [2]);
      t = h.advance(t, THRESHOLDS.TURN_MIN_MS + 40, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
      const steerL = h.tick({ nowMs: t + 20, irLeftBlack: true, irRightBlack: false, distanceCm: 120, trayReleased: false });
      assert.ok(steerL.leftMotor < steerL.rightMotor);
      const steerR = h.tick({ nowMs: t + 40, irLeftBlack: false, irRightBlack: true, distanceCm: 120, trayReleased: false });
      assert.ok(steerR.rightMotor < steerR.leftMotor);
    });

    it('T1-F07-05: Brief white gap < 1000ms recovers cleanly without FAILSAFE', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
      t = h.advance(t, 400, 20, () => ({ irLeftBlack: false, irRightBlack: false })).endMs;
      assert.equal(h.status().state, 'delivering');
      assert.equal(h.status().timers.lineLossMs, 380); // first white tick starts timer
      h.tick({ nowMs: t + 20, irLeftBlack: true, irRightBlack: false, distanceCm: 120, trayReleased: false });
      assert.equal(h.status().state, 'delivering');
      assert.equal(h.status().timers.lineLossMs, 0);
    });
  });

  describe('F8: Table Marker Counting & Debounce', () => {
    it('T1-F08-01: Marker 1 counted after >= 500ms simultaneous black', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(2, 0);
      let t = h.advance(0, 100, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
      t = h.passMarker(t, { holdMs: 520, clearMs: 100 }).endMs;
      assert.equal(h.status().markersCrossed, 1);
      assert.equal(h.status().state, 'delivering');
    });

    it('T1-F08-02: Marker 2 counted on second separated debounced black band', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(3, 0);
      let t = h.advance(0, 100, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
      t = h.passMarker(t, { holdMs: 520, clearMs: 140 }).endMs;
      assert.equal(h.status().markersCrossed, 1);
      t = h.passMarker(t, { holdMs: 520, clearMs: 140 }).endMs;
      assert.equal(h.status().markersCrossed, 2);
      assert.equal(h.status().state, 'delivering');
    });

    it('T1-F08-03: Kitchen departure guard ignores initial Kitchen mark', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(2, 0);
      const run = h.advance(0, 600, 20, () => ({ irLeftBlack: true, irRightBlack: true }));
      assert.equal(run.status.markersCrossed, 0);
      assert.equal(run.status.state, 'delivering');
    });

    it('T1-F08-04: Return marker countdown decrements 2 -> 1 -> 0 to Kitchen IDLE', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(2, 0);
      let t = await completeDeliveryToReturning(h, 0, [2]);
      assert.equal(h.status().returnMarkersRemaining, 2);
      t = h.advance(t, THRESHOLDS.TURN_MIN_MS + 40, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
      t = h.passMarker(t, { holdMs: 520, clearMs: 140 }).endMs;
      assert.equal(h.status().returnMarkersRemaining, 1);
      assert.equal(h.status().state, 'returning');
      t = h.passMarker(t, { holdMs: 520, clearMs: 140 }).endMs;
      assert.equal(h.status().state, 'idle');
      assert.equal(h.status().returnMarkersRemaining, 0);
    });

    it('T1-F08-05: Simulator visually renders track with Kitchen K and Tables 1, 2, 3', async () => {
      assertFileExists('web', 'simulator', 'index.html');
      const server = await startStaticServer({ repoRoot: REPO_ROOT });
      const browser = await getBrowser();
      const page = await browser.newPage(server.simulatorUrl);
      try {
        assert.equal(page.documentStatus, 200);
        const canvas = await getCanvasSignature(page);
        assert.ok(canvas && canvas.width > 100 && canvas.height > 100, 'Expected visible track canvas');
        const hasTableBtns = await page.eval(() => {
          const text = document.body.innerText;
          return text.includes('Table 1') && text.includes('Table 2') && text.includes('Table 3');
        });
        assert.ok(hasTableBtns);
        page.assertNoRuntimeErrors();
      } finally {
        await page.close();
        await server.close();
      }
    });
  });

  describe('F9: 7-State Delivery State Machine', () => {
    it('T1-F09-01: Initial boot state is idle with mode=none and tripTimeMs=0', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      const st = h.status();
      assert.equal(st.state, 'idle');
      assert.equal(st.mode, 'none');
      assert.equal(st.tripTimeMs, 0);
    });

    it('T1-F09-02: Nominal lifecycle visits idle -> delivering -> arrived -> waiting_for_pickup -> returning -> idle', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      const visited = [h.status().state];
      const record = () => {
        const s = h.status().state;
        if (visited[visited.length - 1] !== s) visited.push(s);
      };

      h.ctrl.startSingleOrder(1, 0);
      record();
      let t = h.advance(0, 100, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
      t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
      record();
      t = h.advance(t, THRESHOLDS.ARRIVED_DWELL_MS, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      record();
      t = h.advance(t, 40, 20, () => ({ irLeftBlack: true, irRightBlack: true, trayReleased: true })).endMs;
      record();
      t = await finishReturnToIdle(h, t);
      record();
      assert.deepEqual(visited, ['idle', 'delivering', 'arrived', 'waiting_for_pickup', 'returning', 'idle']);
    });

    it('T1-F09-03: Obstacle detour cycle delivering -> blocked -> delivering', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      h.advance(0, 100, 20);
      h.tick({ nowMs: 120, irLeftBlack: true, irRightBlack: false, distanceCm: 10, trayReleased: false });
      assert.equal(h.status().state, 'blocked');
      h.tick({ nowMs: 140, irLeftBlack: true, irRightBlack: false, distanceCm: 50, trayReleased: false });
      assert.equal(h.status().state, 'delivering');
    });

    it('T1-F09-04: Failsafe transition and recovery delivering -> failsafe -> idle via reset()', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      h.advance(0, 1100, 20, () => ({ irLeftBlack: false, irRightBlack: false }));
      assert.equal(h.status().state, 'failsafe');
      h.ctrl.reset(1120);
      assert.equal(h.status().state, 'idle');
    });

    it('T1-F09-05: Explicit reset() returns to idle with (0,0) from any active state', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      // Delivering
      h.ctrl.startSingleOrder(1, 0);
      h.advance(0, 100, 20);
      let out = h.ctrl.reset(100);
      assert.equal(h.status().state, 'idle');
      assert.deepEqual([out.leftMotor, out.rightMotor], [0, 0]);
      // Blocked
      h.ctrl.startSingleOrder(1, 200);
      h.advance(200, 100, 20, () => ({ distanceCm: 10 }));
      assert.equal(h.status().state, 'blocked');
      out = h.ctrl.reset(300);
      assert.equal(h.status().state, 'idle');
      assert.deepEqual([out.leftMotor, out.rightMotor], [0, 0]);
      // Failsafe
      h.ctrl.startSingleOrder(1, 400);
      h.advance(400, 1100, 20, () => ({ irLeftBlack: false, irRightBlack: false }));
      assert.equal(h.status().state, 'failsafe');
      out = h.ctrl.reset(1500);
      assert.equal(h.status().state, 'idle');
      assert.deepEqual([out.leftMotor, out.rightMotor], [0, 0]);
    });
  });

  describe('F10: Single-Order & Two-Order Routing', () => {
    it('T1-F10-01: Single-order Table 1 serves Table 1 and returns 1 marker to IDLE', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      assert.equal(h.ctrl.startSingleOrder(1, 0), true);
      let t = await completeDeliveryToReturning(h, 0, [1]);
      await finishReturnToIdle(h, t);
      assert.equal(h.status().state, 'idle');
      assert.ok(h.status().lastTripTimeMs > 0);
    });

    it('T1-F10-02: Single-order Table 2 serves Table 2 and returns 2 markers to IDLE', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      assert.equal(h.ctrl.startSingleOrder(2, 0), true);
      let t = await completeDeliveryToReturning(h, 0, [2]);
      await finishReturnToIdle(h, t);
      assert.equal(h.status().state, 'idle');
      assert.ok(h.status().lastTripTimeMs > 0);
    });

    it('T1-F10-03: Single-order Table 3 serves Table 3 and returns 3 markers to IDLE', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      assert.equal(h.ctrl.startSingleOrder(3, 0), true);
      let t = await completeDeliveryToReturning(h, 0, [3]);
      await finishReturnToIdle(h, t);
      assert.equal(h.status().state, 'idle');
      assert.ok(h.status().lastTripTimeMs > 0);
    });

    it('T1-F10-04: Two-order [1, 3] serves both tables sequentially before returning to Kitchen', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      assert.equal(h.ctrl.startTwoOrder(1, 3, 0), true);
      let t = await completeDeliveryToReturning(h, 0, [1, 3]);
      await finishReturnToIdle(h, t);
      assert.equal(h.status().state, 'idle');
    });

    it('T1-F10-05: Two-order adjacent pairs [1, 2] and [2, 3] complete full round trips', async () => {
      const fsmMod = await loadRobotFsm();
      for (const pair of [[1, 2], [2, 3]]) {
        const h = createFsmHarness(fsmMod);
        assert.equal(h.ctrl.startTwoOrder(pair[0], pair[1], 0), true);
        const t = await completeDeliveryToReturning(h, 0, pair);
        await finishReturnToIdle(h, t);
        assert.equal(h.status().state, 'idle');
      }
    });
  });

  describe('F11: Arrival & Pickup Completion', () => {
    it('T1-F11-01: ARRIVED holds (0,0) for 500ms dwell before WAITING_FOR_PICKUP', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
      assert.equal(h.status().state, 'arrived');
      t = h.advance(t, 480, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      assert.equal(h.status().state, 'arrived');
      assert.deepEqual([h.lastOutput.leftMotor, h.lastOutput.rightMotor], [0, 0]);
      h.tick({ nowMs: t + 20, irLeftBlack: true, irRightBlack: true, distanceCm: 120, trayReleased: false });
      assert.equal(h.status().state, 'waiting_for_pickup');
    });

    it('T1-F11-02: Pickup completion via tray HIGH at 2000ms exits WAITING_FOR_PICKUP immediately', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
      t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      t = h.advance(t, 2000, 100, () => ({ irLeftBlack: true, irRightBlack: true, trayReleased: false })).endMs;
      assert.equal(h.status().state, 'waiting_for_pickup');
      h.tick({ nowMs: t + 20, irLeftBlack: true, irRightBlack: true, distanceCm: 120, trayReleased: true });
      assert.equal(h.status().state, 'returning');
    });

    it('T1-F11-03: Pickup completion via 20s (20000ms) timeout when tray stays LOW', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
      t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      const run = h.advance(t, 20000, 100, () => ({ irLeftBlack: true, irRightBlack: true, trayReleased: false }));
      assert.equal(run.status.state, 'returning');
    });

    it('T1-F11-04: pickupRemainingMs counts down from 20000 to ~15000 at 5000ms', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
      t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      assert.equal(h.status().timers.pickupRemainingMs, 20000);
      const run = h.advance(t, 5000, 100, () => ({ irLeftBlack: true, irRightBlack: true, trayReleased: false }));
      assert.equal(run.status.timers.pickupRemainingMs, 15000);
    });

    it('T1-F11-05: Two-order [1, 3] stop 1 pickup advances to DELIVERING stop 2 (not RETURNING)', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startTwoOrder(1, 3, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
      t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      h.tick({ nowMs: t + 20, irLeftBlack: true, irRightBlack: true, distanceCm: 120, trayReleased: true });
      const st = h.status();
      assert.equal(st.state, 'delivering');
      assert.equal(st.currentTargetIndex, 1);
      assert.equal(st.currentTarget, 3);
    });
  });

  describe('F12: Obstacle Handling (BLOCKED)', () => {
    it('T1-F12-01: Immediate transition to BLOCKED with (0,0) on distanceCm=15.0', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      h.advance(0, 100, 20);
      const out = h.tick({ nowMs: 120, irLeftBlack: true, irRightBlack: false, distanceCm: 15.0, trayReleased: false });
      assert.equal(h.status().state, 'blocked');
      assert.deepEqual([out.leftMotor, out.rightMotor], [0, 0]);
    });

    it('T1-F12-02: timers.blockedMs accumulates to 3000 with 0 beeps before 5s', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      const t = h.advance(0, 100, 20).endMs;
      const run = h.advance(t, 3000, 20, () => ({ distanceCm: 15.0 }));
      assert.equal(run.status.state, 'blocked');
      assert.equal(run.status.timers.blockedMs, 2980); // entered on first blocked tick at t+20
      const run2 = h.advance(run.endMs, 20, 20, () => ({ distanceCm: 15.0 }));
      assert.equal(run2.status.timers.blockedMs, 3000);
      assert.equal(run2.status.blockedBeepCount, 0);
    });

    it('T1-F12-03: Excuse-me beep triggers at 5000ms blocked wait', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.advance(t, 20, 20, () => ({ distanceCm: 15.0 })).endMs; // enter BLOCKED at t=120
      const run = h.advance(t, 5000, 20, () => ({ distanceCm: 15.0 }));
      assert.equal(run.status.blockedBeepCount, 1);
      assert.equal(normalizeEnumName(run.lastOutput.buzzerMode), 'EXCUSE_ME');
    });

    it('T1-F12-04: Wait-again cycle triggers second excuse-me beep at 10000ms', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.advance(t, 20, 20, () => ({ distanceCm: 15.0 })).endMs;
      const run = h.advance(t, 10000, 20, () => ({ distanceCm: 15.0 }));
      assert.equal(run.status.blockedBeepCount, 2);
    });

    it('T1-F12-05: Clearing obstacle >= 20cm immediately restores resumeState and resets blockedMs', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.advance(t, 1000, 20, () => ({ distanceCm: 15.0 })).endMs;
      assert.equal(h.status().state, 'blocked');
      h.tick({ nowMs: t + 20, irLeftBlack: true, irRightBlack: false, distanceCm: 25.0, trayReleased: false });
      assert.equal(h.status().state, 'delivering');
      assert.equal(h.status().timers.blockedMs, 0);
    });
  });

  describe('F13: Line-Loss Failsafe (FAILSAFE)', () => {
    it('T1-F13-01: lineLossMs tracks 600ms continuous white without triggering FAILSAFE', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      const run = h.advance(t, 600, 20, () => ({ irLeftBlack: false, irRightBlack: false }));
      assert.equal(run.status.state, 'delivering');
      assert.equal(run.status.timers.lineLossMs, 580); // first white tick starts timer
      const run2 = h.advance(run.endMs, 20, 20, () => ({ irLeftBlack: false, irRightBlack: false }));
      assert.equal(run2.status.timers.lineLossMs, 600);
    });

    it('T1-F13-02: Enters FAILSAFE after > 1000ms continuous line loss with non-empty reason', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      const run = h.advance(0, 1050, 20, () => ({ irLeftBlack: false, irRightBlack: false }));
      assert.equal(run.status.state, 'failsafe');
      assert.deepEqual([run.lastOutput.leftMotor, run.lastOutput.rightMotor], [0, 0]);
      assert.ok(run.status.failsafeReason.length > 0);
    });

    it('T1-F13-03: Remains locked in FAILSAFE even after IR sensors see black again', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 1050, 20, () => ({ irLeftBlack: false, irRightBlack: false })).endMs;
      assert.equal(h.status().state, 'failsafe');
      const afterBlack = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true }));
      assert.equal(afterBlack.status.state, 'failsafe');
      assert.deepEqual([afterBlack.lastOutput.leftMotor, afterBlack.lastOutput.rightMotor], [0, 0]);
    });

    it('T1-F13-04: Explicit reset() clears FAILSAFE to idle and clears failsafeReason', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      const t = h.advance(0, 1050, 20, () => ({ irLeftBlack: false, irRightBlack: false })).endMs;
      assert.equal(h.status().state, 'failsafe');
      h.ctrl.reset(t + 20);
      assert.equal(h.status().state, 'idle');
      assert.equal(h.status().failsafeReason, '');
      assert.equal(h.status().timers.lineLossMs, 0);
    });

    it('T1-F13-05: Line-loss failsafe also triggers during RETURNING', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = await completeDeliveryToReturning(h, 0, [1]);
      t = h.advance(t, THRESHOLDS.TURN_MIN_MS + 40, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
      const run = h.advance(t, 1050, 20, () => ({ irLeftBlack: false, irRightBlack: false }));
      assert.equal(run.status.state, 'failsafe');
    });
  });

  describe('F14: HTTP API Contract', () => {
    it('T1-F14-01: web_server.h/.cpp exist and register /, /api/status, /api/order, /api/reset', () => {
      assertFileExists('firmware', 'include', 'web_server.h');
      const srv = assertFileExists('firmware', 'src', 'web_server.cpp');
      for (const route of ['/', '/api/status', '/api/order', '/api/reset']) {
        assert.ok(srv.content.includes(route), `Missing route ${route} in web_server.cpp`);
      }
    });

    it('T1-F14-02: GET /api/status JSON schema keys present in web_server.cpp & Simulator FSM', async () => {
      const srv = assertFileExists('firmware', 'src', 'web_server.cpp');
      const requiredKeys = [
        'state', 'mode', 'targets', 'currentTargetIndex', 'currentTarget',
        'markersCrossed', 'returnMarkersRemaining', 'tripTimeMs', 'lastTripTimeMs',
        'sensors', 'timers', 'blockedBeepCount', 'failsafeReason',
      ];
      for (const k of requiredKeys) {
        assert.ok(srv.content.includes(`"${k}"`), `Missing JSON key "${k}" in web_server.cpp`);
      }
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      const st = h.status();
      for (const k of requiredKeys) {
        assert.ok(k in st, `Missing status key "${k}" in robot_fsm.js`);
      }
    });

    it('T1-F14-03: Single-order contract supported in web_server.cpp and Simulator engine', async () => {
      const srv = assertFileExists('firmware', 'src', 'web_server.cpp');
      assert.match(srv.content, /"single"/);
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      assert.equal(h.ctrl.startSingleOrder(2, 0), true);
      const st = h.status();
      assert.equal(st.state, 'delivering');
      assert.equal(st.mode, 'single');
      assert.deepEqual(st.targets, [2]);
    });

    it('T1-F14-04: Two-order contract supported in web_server.cpp and Simulator engine', async () => {
      const srv = assertFileExists('firmware', 'src', 'web_server.cpp');
      assert.match(srv.content, /"two"/);
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      assert.equal(h.ctrl.startTwoOrder(1, 3, 0), true);
      const st = h.status();
      assert.equal(st.state, 'delivering');
      assert.equal(st.mode, 'two');
      assert.deepEqual(st.targets, [1, 3]);
    });

    it('T1-F14-05: Reset endpoint /api/reset in web_server.cpp & FSM reset restores idle', async () => {
      const srv = assertFileExists('firmware', 'src', 'web_server.cpp');
      assert.match(srv.content, /\/api\/reset/);
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(2, 0);
      h.ctrl.reset(100);
      const st = h.status();
      assert.equal(st.state, 'idle');
      assert.deepEqual(st.targets, []);
    });
  });

  describe('F15: Phone Web Interface (web/phone/)', () => {
    it('T1-F15-01: Phone UI loads cleanly in Edge CDP with HTTP 200 and zero errors/CDN', async () => {
      assertFileExists('web', 'phone', 'index.html');
      const apiState = new ContractApiState();
      const server = await startStaticServer({
        repoRoot: REPO_ROOT,
        routes: { '/': repoPath('web', 'phone'), '/phone': repoPath('web', 'phone') },
        apiHandler: createContractApiHandler(apiState),
      });
      const browser = await getBrowser();
      const page = await browser.newPage(server.phoneUrl);
      try {
        assert.equal(page.documentStatus, 200);
        await page.waitFor(async () => {
          const text = await page.eval(() => document.body.innerText);
          return text.includes('idle');
        }, { timeoutMs: 3000, label: 'Phone UI initial idle state' });
        page.assertNoRuntimeErrors();
      } finally {
        await page.close();
        await server.close();
      }
    });

    it('T1-F15-02: Submit Single-Order Table 2 via Phone UI sends POST /api/order', async () => {
      assertFileExists('web', 'phone', 'index.html');
      const apiState = new ContractApiState();
      const server = await startStaticServer({
        repoRoot: REPO_ROOT,
        routes: { '/': repoPath('web', 'phone'), '/phone': repoPath('web', 'phone') },
        apiHandler: createContractApiHandler(apiState),
      });
      const browser = await getBrowser();
      const page = await browser.newPage(server.phoneUrl);
      try {
        assert.equal(page.documentStatus, 200);
        await page.waitFor(() => apiState.requests.some((r) => r.path === '/api/status'), { timeoutMs: 3000 }).catch(() => {});
        await dispatchPhoneOrder(page, { mode: 'single', tables: [2], submit: true });
        await page.waitFor(async () => (await readPhoneTelemetry(page)).state === 'delivering', {
          timeoutMs: 3000,
          label: 'Phone UI state delivering',
        });
        const orderReq = apiState.requests.find((r) => r.path === '/api/order' && r.method === 'POST');
        assert.ok(orderReq, 'Expected POST /api/order request');
        assert.deepEqual(orderReq.body, { mode: 'single', tables: [2] });
        page.assertNoRuntimeErrors();
      } finally {
        await page.close();
        await server.close();
      }
    });

    it('T1-F15-03: Submit Two-Order [1, 3] via Phone UI sends POST /api/order', async () => {
      assertFileExists('web', 'phone', 'index.html');
      const apiState = new ContractApiState();
      const server = await startStaticServer({
        repoRoot: REPO_ROOT,
        routes: { '/': repoPath('web', 'phone'), '/phone': repoPath('web', 'phone') },
        apiHandler: createContractApiHandler(apiState),
      });
      const browser = await getBrowser();
      const page = await browser.newPage(server.phoneUrl);
      try {
        assert.equal(page.documentStatus, 200);
        await dispatchPhoneOrder(page, { mode: 'two', tables: [1, 3], submit: true });
        await page.waitFor(async () => (await readPhoneTelemetry(page)).state === 'delivering', {
          timeoutMs: 3000,
          label: 'Phone UI two-order delivering',
        });
        const orderReq = apiState.requests.find((r) => r.path === '/api/order' && r.method === 'POST');
        assert.ok(orderReq);
        assert.deepEqual(orderReq.body, { mode: 'two', tables: [1, 3] });
        page.assertNoRuntimeErrors();
      } finally {
        await page.close();
        await server.close();
      }
    });

    it('T1-F15-04: Phone UI renders all 7 lowercase robot status states', async () => {
      assertFileExists('web', 'phone', 'index.html');
      const apiState = new ContractApiState();
      const server = await startStaticServer({
        repoRoot: REPO_ROOT,
        routes: { '/': repoPath('web', 'phone'), '/phone': repoPath('web', 'phone') },
        apiHandler: createContractApiHandler(apiState),
      });
      const browser = await getBrowser();
      const page = await browser.newPage(server.phoneUrl);
      try {
        assert.equal(page.documentStatus, 200);
        for (const s of ROBOT_STATES) {
          apiState.setState({ state: s });
          await page.waitFor(async () => (await readPhoneTelemetry(page)).state === s, {
            timeoutMs: 3000,
            label: `Phone UI state ${s}`,
          });
        }
        page.assertNoRuntimeErrors();
      } finally {
        await page.close();
        await server.close();
      }
    });

    it('T1-F15-05: Phone UI displays trip time & lastTripTimeMs and handles Reset click', async () => {
      assertFileExists('web', 'phone', 'index.html');
      const apiState = new ContractApiState();
      apiState.setState({
        state: 'delivering',
        mode: 'two',
        targets: [1, 3],
        currentTarget: 1,
        tripTimeMs: 12340,
        lastTripTimeMs: 45670,
      });
      const server = await startStaticServer({
        repoRoot: REPO_ROOT,
        routes: { '/': repoPath('web', 'phone'), '/phone': repoPath('web', 'phone') },
        apiHandler: createContractApiHandler(apiState),
      });
      const browser = await getBrowser();
      const page = await browser.newPage(server.phoneUrl);
      try {
        assert.equal(page.documentStatus, 200);
        await page.waitFor(async () => {
          const tel = await readPhoneTelemetry(page);
          return tel.state === 'delivering' && (tel.tripTimeMs === 12340 || tel.tripTimeText.includes('12'));
        }, { timeoutMs: 3000, label: 'Phone UI trip time render' });

        await findAndClickControl(page, DOM_SPECS.resetBtn);
        await page.waitFor(async () => (await readPhoneTelemetry(page)).state === 'idle', {
          timeoutMs: 3000,
          label: 'Phone UI reset to idle',
        });
        assert.ok(apiState.requests.some((r) => r.path === '/api/reset' && r.method === 'POST'));
        page.assertNoRuntimeErrors();
      } finally {
        await page.close();
        await server.close();
      }
    });
  });

  describe('F16: Interactive Browser Simulator (web/simulator/)', () => {
    it('T1-F16-01: Simulator loads cleanly with zero CDN/errors and non-zero Canvas', async () => {
      assertFileExists('web', 'simulator', 'index.html');
      const server = await startStaticServer({ repoRoot: REPO_ROOT });
      const browser = await getBrowser();
      const page = await browser.newPage(server.simulatorUrl);
      try {
        assert.equal(page.documentStatus, 200);
        const canvas = await getCanvasSignature(page);
        assert.ok(canvas && canvas.width > 100 && canvas.height > 100);
        page.assertNoRuntimeErrors();
      } finally {
        await page.close();
        await server.close();
      }
    });

    it('T1-F16-02: Dual-pane Simulator + Phone control view controls exist', async () => {
      assertFileExists('web', 'simulator', 'index.html');
      const server = await startStaticServer({ repoRoot: REPO_ROOT });
      const browser = await getBrowser();
      const page = await browser.newPage(server.simulatorUrl);
      try {
        assert.equal(page.documentStatus, 200);
        assert.equal((await readControlInfo(page, DOM_SPECS.simulatorPanel)).found, true);
        assert.equal((await readControlInfo(page, DOM_SPECS.phonePanel)).found, true);
        assert.equal((await readControlInfo(page, DOM_SPECS.trackCanvas)).found, true);
        assert.equal((await readControlInfo(page, DOM_SPECS.distanceSlider)).found, true);
        assert.equal((await readControlInfo(page, DOM_SPECS.trayToggle)).found, true);
        assert.equal((await readControlInfo(page, DOM_SPECS.submitOrder)).found, true);
        assert.equal((await readControlInfo(page, DOM_SPECS.resetBtn)).found, true);
        page.assertNoRuntimeErrors();
      } finally {
        await page.close();
        await server.close();
      }
    });

    it('T1-F16-03: Robot visually moves on Canvas and reaches waiting_for_pickup for Table 1', async () => {
      assertFileExists('web', 'simulator', 'index.html');
      const server = await startStaticServer({ repoRoot: REPO_ROOT });
      const browser = await getBrowser();
      const page = await browser.newPage(server.simulatorUrl, { initScript: VIRTUAL_CLOCK_INIT_SCRIPT });
      try {
        assert.equal(page.documentStatus, 200);
        await setSimulatorSpeed(page, 10);
        const beforeSig = await getCanvasSignature(page);
        await dispatchPhoneOrder(page, { mode: 'single', tables: [1], submit: true });
        await advanceVirtualClock(page, 400, 20);
        const midSig = await getCanvasSignature(page);
        assert.notEqual(midSig.dataUrl, beforeSig.dataUrl, 'Expected Canvas visual update as robot moves');
        await stepUntilState(page, 'waiting_for_pickup', { maxVirtualMs: 30000, chunkMs: 80 });
        page.assertNoRuntimeErrors();
      } finally {
        await page.close();
        await server.close();
      }
    });

    it('T1-F16-04: Interactive obstacle, tray lift, and line-loss controls drive FSM', async () => {
      assertFileExists('web', 'simulator', 'index.html');
      const server = await startStaticServer({ repoRoot: REPO_ROOT });
      const browser = await getBrowser();
      const page = await browser.newPage(server.simulatorUrl, { initScript: VIRTUAL_CLOCK_INIT_SCRIPT });
      try {
        assert.equal(page.documentStatus, 200);
        await setSimulatorSpeed(page, 10);
        await dispatchPhoneOrder(page, { mode: 'single', tables: [2], submit: true });
        await advanceVirtualClock(page, 100, 20);
        await findAndClickControl(page, DOM_SPECS.obstacleInject);
        await advanceVirtualClock(page, 40, 20);
        assert.equal((await readPhoneTelemetry(page)).state, 'blocked');
        await findAndClickControl(page, DOM_SPECS.obstacleInject);
        await advanceVirtualClock(page, 40, 20);
        assert.equal((await readPhoneTelemetry(page)).state, 'delivering');

        await findAndClickControl(page, DOM_SPECS.lineLossInject);
        await stepUntilState(page, 'failsafe', { maxVirtualMs: 5000, chunkMs: 50 });
        await findAndClickControl(page, DOM_SPECS.resetBtn);
        await advanceVirtualClock(page, 40, 20);
        assert.equal((await readPhoneTelemetry(page)).state, 'idle');
        page.assertNoRuntimeErrors();
      } finally {
        await page.close();
        await server.close();
      }
    });

    it('T1-F16-05: Trip timer updates live and preserves lastTripTimeMs on return to idle', async () => {
      assertFileExists('web', 'simulator', 'index.html');
      const server = await startStaticServer({ repoRoot: REPO_ROOT });
      const browser = await getBrowser();
      const page = await browser.newPage(server.simulatorUrl, { initScript: VIRTUAL_CLOCK_INIT_SCRIPT });
      try {
        assert.equal(page.documentStatus, 200);
        await setSimulatorSpeed(page, 10);
        await dispatchPhoneOrder(page, { mode: 'single', tables: [1], submit: true });
        await advanceVirtualClock(page, 400, 20);
        const activeTel = await readPhoneTelemetry(page);
        assert.ok(activeTel.tripTimeMs > 0, `Expected live tripTimeMs > 0, got ${activeTel.tripTimeMs}`);
        await stepUntilState(page, 'waiting_for_pickup', { maxVirtualMs: 30000, chunkMs: 80 });
        await findAndClickControl(page, DOM_SPECS.trayToggle);
        await stepUntilState(page, 'idle', { maxVirtualMs: 30000, chunkMs: 80 });
        const doneTel = await readPhoneTelemetry(page);
        assert.ok(doneTel.lastTripTimeMs > 0, `Expected lastTripTimeMs > 0, got ${doneTel.lastTripTimeMs}`);
        page.assertNoRuntimeErrors();
      } finally {
        await page.close();
        await server.close();
      }
    });
  });

  describe('F17: Build, Docs & Integration Readiness', () => {
    it('T1-F17-01: README.md documents all 11 GPIOs, 5V->3.3V divider, 9V power, and commands', () => {
      const readme = assertFileExists('README.md');
      for (const pin of Object.values(REFERENCE_PINS)) {
        assert.ok(readme.content.includes(String(pin)), `README.md missing GPIO ${pin}`);
      }
      assert.match(readme.content, /3\.3\s*V/i, 'README.md missing 5V->3.3V divider doc');
      assert.match(readme.content, /9\s*V/i, 'README.md missing 9V battery power notes');
      assert.match(readme.content, /run_e2e\.mjs|fsm\.test\.mjs|simulator/i);
    });

    it('T1-F17-02: platformio.ini defines [env:esp32dev] & [env:native] and firmware.ino exists', () => {
      const ini = assertFileExists('firmware', 'platformio.ini');
      const ino = assertFileExists('firmware', 'firmware.ino');
      assert.match(ini.content, /\[env:esp32dev\]/);
      assert.match(ini.content, /\[env:native\]/);
      assert.match(ino.content, /setup\s*\(\s*\)/);
      assert.match(ino.content, /loop\s*\(\s*\)/);
    });

    it('T1-F17-03: scripts/build_web_header.mjs & PROGMEM web_ui_generated.h exist', () => {
      assertFileExists('scripts', 'build_web_header.mjs');
      const hdr = assertFileExists('firmware', 'include', 'web_ui_generated.h');
      assert.match(hdr.content, /PROGMEM/);
      assert.match(hdr.content, /Serving Robot|Delivery Control/i);
    });

    it('T1-F17-04: robot_core portable C++17 files and host unit test exist', () => {
      assertFileExists('firmware', 'lib', 'robot_core', 'library.json');
      assertFileExists('firmware', 'lib', 'robot_core', 'include', 'robot_types.h');
      assertFileExists('firmware', 'lib', 'robot_core', 'include', 'delivery_controller.h');
      assertFileExists('firmware', 'lib', 'robot_core', 'src', 'delivery_controller.cpp');
      assertFileExists('firmware', 'test', 'test_delivery_controller.cpp');
    });

    it('T1-F17-05: Firmware / C++ host compile & build verification', () => {
      assertFileExists('firmware', 'platformio.ini');
      assertFileExists('firmware', 'firmware.ino');
      const tools = probeCompilerToolchain();
      assert.ok(
        tools.length > 0,
        'No C++/ESP32 compiler toolchain (arduino-cli, pio, g++, clang++) installed to verify live build'
      );

      const gpp = tools.find((t) => t.name === 'g++' || t.name === 'clang++');
      if (gpp) {
        const outBin = path.join(REPO_ROOT, 'tests', 'e2e', '.tmp_test_core.exe');
        try {
          const res = spawnSync(
            gpp.name,
            [
              '-std=c++17',
              '-I', repoPath('firmware', 'lib', 'robot_core', 'include'),
              repoPath('firmware', 'lib', 'robot_core', 'src', 'delivery_controller.cpp'),
              repoPath('firmware', 'test', 'test_delivery_controller.cpp'),
              '-o', outBin,
            ],
            { encoding: 'utf8', timeout: 30000, windowsHide: true }
          );
          assert.equal(res.status, 0, `C++ compile failed:\n${res.stderr || res.stdout}`);
          const runRes = spawnSync(outBin, [], { encoding: 'utf8', timeout: 15000, windowsHide: true });
          assert.equal(runRes.status, 0, `C++ host tests failed:\n${runRes.stderr || runRes.stdout}`);
        } finally {
          if (fs.existsSync(outBin)) fs.rmSync(outBin, { force: true });
        }
      }

      const arduinoCli = tools.find((t) => t.name === 'arduino-cli');
      if (arduinoCli) {
        const res = spawnSync(
          'arduino-cli',
          [
            'compile',
            '--fqbn', 'esp32:esp32:esp32',
            '--libraries', repoPath('firmware', 'lib'),
            repoPath('firmware'),
          ],
          { encoding: 'utf8', timeout: 120000, windowsHide: true }
        );
        assert.equal(res.status, 0, `arduino-cli ESP32 compile failed:\n${res.stderr || res.stdout}`);
      }
    });
  });
});
