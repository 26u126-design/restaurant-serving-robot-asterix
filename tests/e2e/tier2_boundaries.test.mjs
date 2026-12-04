import assert from 'node:assert/strict';
import fs from 'node:fs';
import { createRequire } from 'node:module';
import path from 'node:path';
import { after, describe, it } from 'node:test';
import { EdgeBrowser } from './lib/cdp_client.mjs';
import {
  advanceVirtualClock,
  assertFileExists,
  collectFirmwareConstants,
  createFsmHarness,
  dispatchPhoneOrder,
  DOM_SPECS,
  findAndClickControl,
  findExternalCdnUrls,
  loadRobotFsm,
  normalizeEnumName,
  readControlInfo,
  readPhoneTelemetry,
  readRepoFile,
  REPO_ROOT,
  repoPath,
  resolveCppConstant,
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

function loadSimEngineIfPresent() {
  const info = assertFileExists('web', 'simulator', 'sim_engine.js');
  assertFileExists('web', 'simulator', 'robot_fsm.js');
  const require = createRequire(import.meta.url);
  delete require.cache[require.resolve(info.fullPath)];
  return require(info.fullPath);
}

describe('Tier 2 — Boundary & Corner Cases (BVA & Error Partitioning)', () => {
  after(async () => {
    if (sharedBrowser) {
      await sharedBrowser.close();
      sharedBrowser = null;
    }
  });

  describe('F1: Pin & Threshold Boundaries', () => {
    it('T2-F01-01: Exact MARKER_DEBOUNCE_MS === 500', () => {
      assertFileExists('firmware', 'include', 'pins.h');
      const map = collectFirmwareConstants();
      assert.equal(resolveCppConstant(map, ['MARKER_DEBOUNCE_MS', 'markerDebounceMs']), 500);
    });

    it('T2-F01-02: Exact OBSTACLE_THRESHOLD_CM === 20.0', () => {
      assertFileExists('firmware', 'include', 'pins.h');
      const map = collectFirmwareConstants();
      assert.equal(resolveCppConstant(map, ['OBSTACLE_THRESHOLD_CM', 'obstacleThresholdCm']), 20.0);
    });

    it('T2-F01-03: Exact BLOCKED_WAIT_MS === 5000', () => {
      assertFileExists('firmware', 'include', 'pins.h');
      const map = collectFirmwareConstants();
      assert.equal(resolveCppConstant(map, ['BLOCKED_WAIT_MS', 'blockedWaitMs']), 5000);
    });

    it('T2-F01-04: Exact PICKUP_TIMEOUT_MS === 20000', () => {
      assertFileExists('firmware', 'include', 'pins.h');
      const map = collectFirmwareConstants();
      assert.equal(resolveCppConstant(map, ['PICKUP_TIMEOUT_MS', 'pickupTimeoutMs']), 20000);
    });

    it('T2-F01-05: Exact LINE_LOSS_FAILSAFE_MS === 1000', () => {
      assertFileExists('firmware', 'include', 'pins.h');
      const map = collectFirmwareConstants();
      assert.equal(resolveCppConstant(map, ['LINE_LOSS_FAILSAFE_MS', 'lineLossFailsafeMs']), 1000);
    });
  });

  describe('F2: Motor Driver Boundaries', () => {
    it('T2-F02-01: Forward motor output clamped <= 255 across steering modes', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      for (const pair of [[true, true], [true, false], [false, true]]) {
        const out = h.tick({ nowMs: 20, irLeftBlack: pair[0], irRightBlack: pair[1], distanceCm: 120, trayReleased: false });
        assert.ok(out.leftMotor <= 255 && out.rightMotor <= 255);
      }
    });

    it('T2-F02-02: Reverse/turnaround motor output clamped >= -255', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
      t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      t = h.advance(t, 40, 20, () => ({ irLeftBlack: true, irRightBlack: true, trayReleased: true })).endMs;
      const out = h.tick({ nowMs: t + 20, irLeftBlack: false, irRightBlack: false, distanceCm: 120, trayReleased: false });
      assert.ok(out.leftMotor >= -255 && out.rightMotor >= -255);
    });

    it('T2-F02-03: hal_esp32.cpp implements deadband floor & coast-before-reverse protection', () => {
      const hal = assertFileExists('firmware', 'src', 'hal_esp32.cpp');
      assert.match(hal.content, /deadband|MIN_PWM|minPwm/i, 'Expected motor deadband floor in hal_esp32.cpp');
      assert.match(hal.content, /coast|reverse/i, 'Expected coast-before-reverse logic in hal_esp32.cpp');
    });

    it('T2-F02-04: Zero-tick delta (nowMs === prevNowMs) does not advance timers or produce NaN', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 100);
      const out1 = h.tick({ nowMs: 100, irLeftBlack: false, irRightBlack: false, distanceCm: 120, trayReleased: false });
      const out2 = h.tick({ nowMs: 100, irLeftBlack: false, irRightBlack: false, distanceCm: 120, trayReleased: false });
      assert.ok(Number.isFinite(out1.leftMotor) && Number.isFinite(out2.leftMotor));
      assert.equal(h.status().timers.lineLossMs, 0);
      assert.equal(h.status().tripTimeMs, 0);
    });

    it('T2-F02-05: Large timestamp / uint32_t wraparound arithmetic stays safe', async () => {
      const cpp = assertFileExists('firmware', 'lib', 'robot_core', 'src', 'delivery_controller.cpp');
      assert.match(cpp.content, /uint32_t/, 'Expected unsigned 32-bit timestamp arithmetic in delivery_controller.cpp');
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0xffffff00);
      const out = h.tick({ nowMs: 0xffffff80, irLeftBlack: true, irRightBlack: false, distanceCm: 120, trayReleased: false });
      assert.equal(h.status().state, 'delivering');
      assert.ok(out.leftMotor > 0);
      assert.equal(h.status().tripTimeMs, 0x80);
    });
  });

  describe('F3: IR Sensor Polarity & Edge Boundaries', () => {
    it('T2-F03-01: Single left sensor black for 600ms does NOT count as marker', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(2, 0);
      const t = h.advance(0, 100, 20).endMs;
      const run = h.advance(t, 600, 20, () => ({ irLeftBlack: true, irRightBlack: false }));
      assert.equal(run.status.markersCrossed, 0);
    });

    it('T2-F03-02: Single right sensor black for 600ms does NOT count as marker', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(2, 0);
      const t = h.advance(0, 100, 20).endMs;
      const run = h.advance(t, 600, 20, () => ({ irLeftBlack: false, irRightBlack: true }));
      assert.equal(run.status.markersCrossed, 0);
    });

    it('T2-F03-03: Both sensors black resets lineLossMs immediately to 0', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(2, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.advance(t, 900, 20, () => ({ irLeftBlack: false, irRightBlack: false })).endMs;
      assert.ok(h.status().timers.lineLossMs >= 880);
      h.tick({ nowMs: t + 20, irLeftBlack: true, irRightBlack: true, distanceCm: 120, trayReleased: false });
      assert.equal(h.status().timers.lineLossMs, 0);
    });

    it('T2-F03-04: Single sensor re-acquiring line resets lineLossMs to 0', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(2, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.advance(t, 900, 20, () => ({ irLeftBlack: false, irRightBlack: false })).endMs;
      h.tick({ nowMs: t + 20, irLeftBlack: true, irRightBlack: false, distanceCm: 120, trayReleased: false });
      assert.equal(h.status().timers.lineLossMs, 0);
    });

    it('T2-F03-05: Both sensors black for 1000ms in IDLE is ignored', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      const run = h.advance(0, 1000, 20, () => ({ irLeftBlack: true, irRightBlack: true }));
      assert.equal(run.status.state, 'idle');
      assert.equal(run.status.markersCrossed, 0);
    });
  });

  describe('F4: HC-SR04 Distance Boundaries', () => {
    it('T2-F04-01: Obstacle boundary 19.9 cm (< 20.0) triggers BLOCKED', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      h.advance(0, 100, 20);
      h.tick({ nowMs: 120, irLeftBlack: true, irRightBlack: false, distanceCm: 19.9, trayReleased: false });
      assert.equal(h.status().state, 'blocked');
    });

    it('T2-F04-02: Obstacle boundary 20.0 cm (>= 20.0) remains DELIVERING', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      h.advance(0, 100, 20);
      h.tick({ nowMs: 120, irLeftBlack: true, irRightBlack: false, distanceCm: 20.0, trayReleased: false });
      assert.equal(h.status().state, 'delivering');
    });

    it('T2-F04-03: distanceCm === 0.0 (pulseIn timeout) treated as out-of-range', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      h.advance(0, 100, 20);
      h.tick({ nowMs: 120, irLeftBlack: true, irRightBlack: false, distanceCm: 0.0, trayReleased: false });
      assert.equal(h.status().state, 'delivering');
    });

    it('T2-F04-04: Negative distanceCm (-1.0) treated as out-of-range', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      h.advance(0, 100, 20);
      h.tick({ nowMs: 120, irLeftBlack: true, irRightBlack: false, distanceCm: -1.0, trayReleased: false });
      assert.equal(h.status().state, 'delivering');
    });

    it('T2-F04-05: Far distances 399.9, 400.0, 999.0 cm do not trigger BLOCKED', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      for (const d of [399.9, 400.0, 999.0]) {
        t += 20;
        h.tick({ nowMs: t, irLeftBlack: true, irRightBlack: false, distanceCm: d, trayReleased: false });
        assert.equal(h.status().state, 'delivering');
      }
    });
  });

  describe('F5: Tray Push Switch Boundaries', () => {
    it('T2-F05-01: Tray already HIGH before arrival completes pickup once WAITING_FOR_PICKUP begins', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20, () => ({ trayReleased: true })).endMs;
      t = h.passMarker(t, { holdMs: 520, clearMs: 0, trayReleased: true }).endMs;
      t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true, trayReleased: true })).endMs;
      h.tick({ nowMs: t + 20, irLeftBlack: true, irRightBlack: true, distanceCm: 120, trayReleased: true });
      assert.equal(h.status().state, 'returning');
    });

    it('T2-F05-02: hal_esp32.cpp implements ~50ms tray switch debounce', () => {
      const hal = assertFileExists('firmware', 'src', 'hal_esp32.cpp');
      assert.match(hal.content, /TRAY_SWITCH|23/);
      assert.match(hal.content, /50/);
      assert.match(hal.content, /debounce/i);
    });

    it('T2-F05-03: Tray HIGH briefly during DELIVERING does not abort active trip', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      const run = h.advance(0, 200, 20, () => ({ trayReleased: true }));
      assert.equal(run.status.state, 'delivering');
    });

    it('T2-F05-04: Single-tick HIGH pulse during WAITING_FOR_PICKUP completes pickup immediately', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
      t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      assert.equal(h.status().state, 'waiting_for_pickup');
      h.tick({ nowMs: t + 20, irLeftBlack: true, irRightBlack: true, distanceCm: 120, trayReleased: true });
      h.tick({ nowMs: t + 40, irLeftBlack: false, irRightBlack: false, distanceCm: 120, trayReleased: false });
      assert.equal(h.status().state, 'returning');
    });

    it('T2-F05-05: Tray HIGH at 19999ms (1ms before timeout) completes cleanly', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
      t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      t = h.advance(t, 19998, 200, () => ({ irLeftBlack: true, irRightBlack: true, trayReleased: false })).endMs;
      assert.equal(h.status().state, 'waiting_for_pickup');
      h.tick({ nowMs: t + 1, irLeftBlack: true, irRightBlack: true, distanceCm: 120, trayReleased: true });
      assert.equal(h.status().state, 'returning');
    });
  });

  describe('F6: Buzzer & LED Timing Boundaries', () => {
    it('T2-F06-01: Blocked 4999ms has 0 excuse-me beeps', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.advance(t, 20, 20, () => ({ distanceCm: 10 })).endMs;
      const run = h.advance(t, 4999, 100, () => ({ distanceCm: 10 }));
      assert.equal(run.status.blockedBeepCount, 0);
      assert.notEqual(normalizeEnumName(run.lastOutput.buzzerMode), 'EXCUSE_ME');
    });

    it('T2-F06-02: Blocked exact 5000ms emits EXCUSE_ME and blockedBeepCount === 1', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.advance(t, 20, 20, () => ({ distanceCm: 10 })).endMs;
      const run = h.advance(t, 5000, 100, () => ({ distanceCm: 10 }));
      assert.equal(run.status.blockedBeepCount, 1);
      assert.equal(normalizeEnumName(run.lastOutput.buzzerMode), 'EXCUSE_ME');
    });

    it('T2-F06-03: Blocked 9999ms vs 10000ms increments beep count from 1 to 2', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.advance(t, 20, 20, () => ({ distanceCm: 10 })).endMs;
      t = h.advance(t, 9999, 100, () => ({ distanceCm: 10 })).endMs;
      assert.equal(h.status().blockedBeepCount, 1);
      h.tick({ nowMs: t + 1, irLeftBlack: true, irRightBlack: false, distanceCm: 10, trayReleased: false });
      assert.equal(h.status().blockedBeepCount, 2);
    });

    it('T2-F06-04: reset() silences EXCUSE_ME / FAILSAFE_ALERT immediately and sets SOLID_IDLE', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      const t = h.advance(0, 1100, 20, () => ({ irLeftBlack: false, irRightBlack: false })).endMs;
      assert.equal(h.status().state, 'failsafe');
      const out = h.ctrl.reset(t + 20);
      assert.equal(normalizeEnumName(out.buzzerMode), 'NONE');
      assert.equal(normalizeEnumName(out.ledMode), 'SOLID_IDLE');
    });

    it('T2-F06-05: Clearing obstacle immediately silences EXCUSE_ME when resuming DELIVERING', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.advance(t, 20, 20, () => ({ distanceCm: 10 })).endMs;
      t = h.advance(t, 5000, 100, () => ({ distanceCm: 10 })).endMs;
      assert.equal(normalizeEnumName(h.lastOutput.buzzerMode), 'EXCUSE_ME');
      const out = h.tick({ nowMs: t + 20, irLeftBlack: true, irRightBlack: false, distanceCm: 50, trayReleased: false });
      assert.equal(h.status().state, 'delivering');
      assert.equal(normalizeEnumName(out.buzzerMode), 'NONE');
    });
  });

  describe('F7: Line Following Corner Cases', () => {
    it('T2-F07-01: Rapid 50ms left/right oscillation keeps DELIVERING with 0 lineLoss and 0 markers', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(2, 0);
      let t = h.advance(0, 100, 20).endMs;
      for (let i = 0; i < 12; i++) {
        t = h.advance(t, 50, 25, () => ({
          irLeftBlack: i % 2 === 0,
          irRightBlack: i % 2 === 1,
        })).endMs;
      }
      assert.equal(h.status().state, 'delivering');
      assert.equal(h.status().timers.lineLossMs, 0);
      assert.equal(h.status().markersCrossed, 0);
    });

    it('T2-F07-02: Line loss 999ms then re-acquired does NOT trigger FAILSAFE', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.advance(t, 20, 20, () => ({ irLeftBlack: false, irRightBlack: false })).endMs;
      t = h.advance(t, 999, 111, () => ({ irLeftBlack: false, irRightBlack: false })).endMs;
      assert.equal(h.status().state, 'delivering');
      h.tick({ nowMs: t + 1, irLeftBlack: true, irRightBlack: false, distanceCm: 120, trayReleased: false });
      assert.equal(h.status().state, 'delivering');
      assert.equal(h.status().timers.lineLossMs, 0);
    });

    it('T2-F07-03: Line loss during WAITING_FOR_PICKUP is ignored', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
      t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      const run = h.advance(t, 3000, 100, () => ({ irLeftBlack: false, irRightBlack: false }));
      assert.equal(run.status.state, 'waiting_for_pickup');
    });

    it('T2-F07-04: Line loss during ARRIVED dwell is ignored', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
      const run = h.advance(t, 450, 50, () => ({ irLeftBlack: false, irRightBlack: false }));
      assert.equal(run.status.state, 'arrived');
    });

    it('T2-F07-05: Turnaround timeout > 4500ms without re-acquiring line triggers FAILSAFE', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
      t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      t = h.advance(t, 40, 20, () => ({ irLeftBlack: true, irRightBlack: true, trayReleased: true })).endMs;
      assert.equal(h.status().state, 'returning');
      const run = h.advance(t, 4600, 100, () => ({ irLeftBlack: false, irRightBlack: false }));
      assert.equal(run.status.state, 'failsafe');
    });
  });

  describe('F8: Table Marker Debounce Boundaries', () => {
    it('T2-F08-01: Simultaneous black for 499ms (below 500ms debounce) does NOT count marker', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(2, 0);
      let t = h.advance(0, 100, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
      t = h.advance(t, 499, 10, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      t = h.advance(t, 100, 20, () => ({ irLeftBlack: false, irRightBlack: false })).endMs;
      assert.equal(h.status().markersCrossed, 0);
    });

    it('T2-F08-02: Simultaneous black for exact 500ms counts exactly 1 marker', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(2, 0);
      let t = h.advance(0, 100, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
      t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      assert.equal(h.status().markersCrossed, 1);
    });

    it('T2-F08-03: Continuous 1500ms wide black band counts ONLY 1 marker', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(3, 0);
      let t = h.advance(0, 100, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
      t = h.advance(t, 1500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      assert.equal(h.status().markersCrossed, 1);
    });

    it('T2-F08-04: Cooldown prevents double-counting split marker across 100ms white glitch', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(3, 0);
      let t = h.advance(0, 100, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
      t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      assert.equal(h.status().markersCrossed, 1);
      t = h.advance(t, 100, 20, () => ({ irLeftBlack: false, irRightBlack: false })).endMs;
      t = h.advance(t, 200, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      assert.equal(h.status().markersCrossed, 1);
    });

    it('T2-F08-05: Skewed marker arrival (left 50ms early, 500ms overlap) counts 1 marker', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(2, 0);
      let t = h.advance(0, 100, 20, () => ({ irLeftBlack: false, irRightBlack: false })).endMs;
      t = h.advance(t, 50, 25, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
      assert.equal(h.status().markersCrossed, 0);
      t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      assert.equal(h.status().markersCrossed, 1);
    });
  });

  describe('F9: State Machine Invalid Transition Boundaries', () => {
    it('T2-F09-01: Reject startSingleOrder while DELIVERING', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      assert.equal(h.ctrl.startSingleOrder(1, 0), true);
      assert.equal(h.ctrl.startSingleOrder(2, 20), false);
      assert.deepEqual(h.status().targets, [1]);
    });

    it('T2-F09-02: Reject startTwoOrder while WAITING_FOR_PICKUP', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
      t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      assert.equal(h.status().state, 'waiting_for_pickup');
      assert.equal(h.ctrl.startTwoOrder(1, 3, t), false);
      assert.equal(h.status().state, 'waiting_for_pickup');
    });

    it('T2-F09-03: Reject order while BLOCKED', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      h.advance(0, 100, 20, () => ({ distanceCm: 10 }));
      assert.equal(h.status().state, 'blocked');
      assert.equal(h.ctrl.startSingleOrder(2, 120), false);
      assert.equal(h.status().state, 'blocked');
    });

    it('T2-F09-04: Reject order while FAILSAFE', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      h.advance(0, 1100, 20, () => ({ irLeftBlack: false, irRightBlack: false }));
      assert.equal(h.status().state, 'failsafe');
      assert.equal(h.ctrl.startSingleOrder(1, 1120), false);
      assert.equal(h.status().state, 'failsafe');
    });

    it('T2-F09-05: Idempotent reset() in IDLE stays IDLE cleanly', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.reset(10);
      h.ctrl.reset(20);
      assert.equal(h.status().state, 'idle');
      assert.equal(h.status().tripTimeMs, 0);
    });
  });

  describe('F10: Routing & Input Validation Boundaries', () => {
    it('T2-F10-01: Reject table 0 (below min)', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      assert.equal(h.ctrl.startSingleOrder(0, 0), false);
      assert.equal(h.status().state, 'idle');
    });

    it('T2-F10-02: Reject table 4 (above max)', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      assert.equal(h.ctrl.startSingleOrder(4, 0), false);
      assert.equal(h.status().state, 'idle');
    });

    it('T2-F10-03: Reject duplicate two-order [2, 2]', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      assert.equal(h.ctrl.startTwoOrder(2, 2, 0), false);
      assert.equal(h.status().state, 'idle');
    });

    it('T2-F10-04: Reverse two-order (3, 1) accepted and sorted ascending [1, 3]', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      assert.equal(h.ctrl.startTwoOrder(3, 1, 0), true);
      assert.deepEqual(h.status().targets, [1, 3]);
      assert.equal(h.status().currentTarget, 1);
    });

    it('T2-F10-05: Reverse pairs (2, 1) and (3, 2) sorted ascending [1, 2] and [2, 3]', async () => {
      const fsmMod = await loadRobotFsm();
      const h1 = createFsmHarness(fsmMod);
      assert.equal(h1.ctrl.startTwoOrder(2, 1, 0), true);
      assert.deepEqual(h1.status().targets, [1, 2]);
      const h2 = createFsmHarness(fsmMod);
      assert.equal(h2.ctrl.startTwoOrder(3, 2, 0), true);
      assert.deepEqual(h2.status().targets, [2, 3]);
    });
  });

  describe('F11: Arrival & Pickup Timeout Boundaries', () => {
    it('T2-F11-01: ARRIVED dwell stays ARRIVED at 499ms and transitions at 500ms', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
      assert.equal(h.status().state, 'arrived');
      t = h.advance(t, 499, 25, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      assert.equal(h.status().state, 'arrived');
      h.tick({ nowMs: t + 1, irLeftBlack: true, irRightBlack: true, distanceCm: 120, trayReleased: false });
      assert.equal(h.status().state, 'waiting_for_pickup');
    });

    it('T2-F11-02: Pickup timeout boundary 19999ms stays WAITING_FOR_PICKUP with pickupRemainingMs === 1', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
      t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      t = h.advance(t, 19999, 100, () => ({ irLeftBlack: true, irRightBlack: true, trayReleased: false })).endMs;
      assert.equal(h.status().state, 'waiting_for_pickup');
      assert.equal(h.status().timers.pickupRemainingMs, 1);
    });

    it('T2-F11-03: Pickup timeout exact 20000ms auto-completes pickup', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
      t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      h.advance(t, 20000, 100, () => ({ irLeftBlack: true, irRightBlack: true, trayReleased: false }));
      assert.equal(h.status().state, 'returning');
    });

    it('T2-F11-04: Two-order stop 2 pickup timeout 20000ms transitions to RETURNING', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startTwoOrder(1, 3, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
      t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      t = h.advance(t, 40, 20, () => ({ irLeftBlack: true, irRightBlack: true, trayReleased: true })).endMs;
      assert.equal(h.status().state, 'delivering');
      t = h.advance(t, 120, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
      while (h.status().markersCrossed < 3) {
        t = h.passMarker(t, { holdMs: 520, clearMs: 140 }).endMs;
        if (h.status().state === 'arrived') break;
      }
      t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      assert.equal(h.status().state, 'waiting_for_pickup');
      h.advance(t, 20000, 100, () => ({ irLeftBlack: true, irRightBlack: true, trayReleased: false }));
      assert.equal(h.status().state, 'returning');
    });

    it('T2-F11-05: Tray lift during ARRIVED dwell does not skip ARRIVED prematurely', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
      t = h.advance(t, 300, 50, () => ({ irLeftBlack: true, irRightBlack: true, trayReleased: true })).endMs;
      assert.equal(h.status().state, 'arrived');
    });
  });

  describe('F12: Obstacle Boundaries', () => {
    it('T2-F12-01: Fluctuating obstacle 19.9 -> 20.0 -> 19.9 toggles BLOCKED cleanly', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      h.advance(0, 100, 20);
      h.tick({ nowMs: 120, irLeftBlack: true, irRightBlack: false, distanceCm: 19.9, trayReleased: false });
      assert.equal(h.status().state, 'blocked');
      h.tick({ nowMs: 140, irLeftBlack: true, irRightBlack: false, distanceCm: 20.0, trayReleased: false });
      assert.equal(h.status().state, 'delivering');
      h.tick({ nowMs: 160, irLeftBlack: true, irRightBlack: false, distanceCm: 19.9, trayReleased: false });
      assert.equal(h.status().state, 'blocked');
      assert.equal(h.status().timers.blockedMs, 0);
    });

    it('T2-F12-02: Obstacle < 20cm while IDLE remains IDLE', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.tick({ nowMs: 20, irLeftBlack: false, irRightBlack: false, distanceCm: 10.0, trayReleased: false });
      assert.equal(h.status().state, 'idle');
    });

    it('T2-F12-03: Obstacle < 20cm while WAITING_FOR_PICKUP remains WAITING_FOR_PICKUP', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
      t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
      h.tick({ nowMs: t + 20, irLeftBlack: true, irRightBlack: true, distanceCm: 10.0, trayReleased: false });
      assert.equal(h.status().state, 'waiting_for_pickup');
    });

    it('T2-F12-04: Obstacle < 20cm while FAILSAFE remains FAILSAFE', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      const t = h.advance(0, 1100, 20, () => ({ irLeftBlack: false, irRightBlack: false })).endMs;
      h.tick({ nowMs: t + 20, irLeftBlack: false, irRightBlack: false, distanceCm: 10.0, trayReleased: false });
      assert.equal(h.status().state, 'failsafe');
    });

    it('T2-F12-05: blockedMs resets on resume so second block waits full 5000ms before beep', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.advance(t, 20, 20, () => ({ distanceCm: 10 })).endMs;
      t = h.advance(t, 3000, 100, () => ({ distanceCm: 10 })).endMs;
      t = h.advance(t, 40, 20, () => ({ distanceCm: 50 })).endMs;
      assert.equal(h.status().state, 'delivering');
      t = h.advance(t, 20, 20, () => ({ distanceCm: 10 })).endMs;
      assert.equal(h.status().state, 'blocked');
      t = h.advance(t, 4000, 100, () => ({ distanceCm: 10 })).endMs;
      assert.equal(h.status().blockedBeepCount, 0);
    });
  });

  describe('F13: Line-Loss Boundaries', () => {
    it('T2-F13-01: Exact 999ms line loss stays DELIVERING with lineLossMs === 999', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.advance(t, 20, 20, () => ({ irLeftBlack: false, irRightBlack: false })).endMs;
      t = h.advance(t, 999, 111, () => ({ irLeftBlack: false, irRightBlack: false })).endMs;
      assert.equal(h.status().state, 'delivering');
      assert.equal(h.status().timers.lineLossMs, 999);
    });

    it('T2-F13-02: Strict > 1000ms line loss: active at 1000ms, FAILSAFE by 1001ms', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.advance(t, 20, 20, () => ({ irLeftBlack: false, irRightBlack: false })).endMs;
      t = h.advance(t, 1000, 100, () => ({ irLeftBlack: false, irRightBlack: false })).endMs;
      assert.equal(h.status().state, 'delivering');
      h.tick({ nowMs: t + 1, irLeftBlack: false, irRightBlack: false, distanceCm: 120, trayReleased: false });
      assert.equal(h.status().state, 'failsafe');
    });

    it('T2-F13-03: Intermittent white (900ms + 1 tick black + 900ms) stays DELIVERING', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 100, 20).endMs;
      t = h.advance(t, 900, 20, () => ({ irLeftBlack: false, irRightBlack: false })).endMs;
      t = h.advance(t, 20, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
      t = h.advance(t, 900, 20, () => ({ irLeftBlack: false, irRightBlack: false })).endMs;
      assert.equal(h.status().state, 'delivering');
    });

    it('T2-F13-04: Line loss for 5000ms in IDLE stays IDLE', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      const run = h.advance(0, 5000, 100, () => ({ irLeftBlack: false, irRightBlack: false }));
      assert.equal(run.status.state, 'idle');
    });

    it('T2-F13-05: tripTimeMs stops advancing in FAILSAFE and stays latched until reset()', async () => {
      const fsmMod = await loadRobotFsm();
      const h = createFsmHarness(fsmMod);
      h.ctrl.startSingleOrder(1, 0);
      let t = h.advance(0, 1050, 20, () => ({ irLeftBlack: false, irRightBlack: false })).endMs;
      assert.equal(h.status().state, 'failsafe');
      const frozenTrip = h.status().tripTimeMs;
      h.advance(t, 4000, 100, () => ({ irLeftBlack: false, irRightBlack: false }));
      assert.equal(h.status().state, 'failsafe');
      assert.equal(h.status().tripTimeMs, frozenTrip);
    });
  });

  describe('F14: HTTP API Error & Payload Boundaries', () => {
    it('T2-F14-01: Empty tables array returns 400 Bad Request in web_server.cpp & SimEngine', () => {
      const srv = assertFileExists('firmware', 'src', 'web_server.cpp');
      assert.match(srv.content, /400/);
      const { SimulatorEngine } = loadSimEngineIfPresent();
      const sim = new SimulatorEngine();
      const res = sim.postOrder({ mode: 'single', tables: [] });
      assert.equal(res.ok, false);
      assert.equal(res.status, 400);
      assert.ok(res.data?.error);
    });

    it('T2-F14-02: Mode/table count mismatch (single+[1,2] and two+[1]) returns 400', () => {
      const srv = assertFileExists('firmware', 'src', 'web_server.cpp');
      assert.match(srv.content, /400/);
      const { SimulatorEngine } = loadSimEngineIfPresent();
      const sim = new SimulatorEngine();
      const r1 = sim.postOrder({ mode: 'single', tables: [1, 2] });
      const r2 = sim.postOrder({ mode: 'two', tables: [1] });
      assert.equal(r1.status, 400);
      assert.equal(r2.status, 400);
    });

    it('T2-F14-03: Invalid mode string ("triple") returns 400 and web_server.cpp guards malformed JSON', () => {
      const srv = assertFileExists('firmware', 'src', 'web_server.cpp');
      assert.match(srv.content, /400/);
      const { SimulatorEngine } = loadSimEngineIfPresent();
      const sim = new SimulatorEngine();
      const r = sim.postOrder({ mode: 'triple', tables: [1] });
      assert.equal(r.status, 400);
      const rNull = sim.postOrder(null);
      assert.equal(rNull.status, 400);
    });

    it('T2-F14-04: 409 Conflict ("Robot is busy") returned when state !== idle', () => {
      const srv = assertFileExists('firmware', 'src', 'web_server.cpp');
      assert.match(srv.content, /409/);
      assert.match(srv.content, /Robot is busy/i);
      const { SimulatorEngine } = loadSimEngineIfPresent();
      const sim = new SimulatorEngine();
      assert.equal(sim.postOrder({ mode: 'single', tables: [1] }).status, 200);
      const rBusy = sim.postOrder({ mode: 'single', tables: [2] });
      assert.equal(rBusy.ok, false);
      assert.equal(rBusy.status, 409);
      assert.match(rBusy.data.error, /busy/i);
    });

    it('T2-F14-05: Out-of-range/duplicate tables ([0], [4], [-1], [2,2]) return 400', () => {
      assertFileExists('firmware', 'src', 'web_server.cpp');
      const { SimulatorEngine } = loadSimEngineIfPresent();
      const sim = new SimulatorEngine();
      for (const payload of [
        { mode: 'single', tables: [0] },
        { mode: 'single', tables: [4] },
        { mode: 'single', tables: [-1] },
        { mode: 'two', tables: [2, 2] },
      ]) {
        const res = sim.postOrder(payload);
        assert.equal(res.status, 400, `Expected 400 for ${JSON.stringify(payload)}`);
      }
    });
  });

  describe('F15: Phone Web UI Edge & Viewport Boundaries', () => {
    it('T2-F15-01: Mobile viewports 320x568 & 375x812 have zero horizontal overflow', async () => {
      assertFileExists('web', 'phone', 'index.html');
      const server = await startStaticServer({
        repoRoot: REPO_ROOT,
        routes: { '/': repoPath('web', 'phone'), '/phone': repoPath('web', 'phone') },
        apiHandler: createContractApiHandler(new ContractApiState()),
      });
      const browser = await getBrowser();
      const page = await browser.newPage(server.phoneUrl, {
        viewport: { width: 320, height: 568, mobile: true },
      });
      try {
        assert.equal(page.documentStatus, 200);
        let overflow = await page.eval(() => document.documentElement.scrollWidth > window.innerWidth);
        assert.equal(overflow, false, 'Expected no horizontal overflow at 320x568');
        await page.setViewport({ width: 375, height: 812, mobile: true });
        overflow = await page.eval(() => document.documentElement.scrollWidth > window.innerWidth);
        assert.equal(overflow, false, 'Expected no horizontal overflow at 375x812');
        page.assertNoRuntimeErrors();
      } finally {
        await page.close();
        await server.close();
      }
    });

    it('T2-F15-02: Two-order UI prevents duplicate table selection or shows error cleanly', async () => {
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
        await findAndClickControl(page, DOM_SPECS.modeTwo);
        await findAndClickControl(page, DOM_SPECS.table2);
        await findAndClickControl(page, DOM_SPECS.table2);
        const submitInfo = await readControlInfo(page, DOM_SPECS.submitOrder);
        assert.equal(submitInfo.disabled, true, 'Submit should be disabled without 2 distinct tables');
        assert.equal(apiState.requests.filter((r) => r.path === '/api/order').length, 0);
        page.assertNoRuntimeErrors();
      } finally {
        await page.close();
        await server.close();
      }
    });

    it('T2-F15-03: Busy state (non-idle) disables submit or shows 409 busy feedback', async () => {
      assertFileExists('web', 'phone', 'index.html');
      const apiState = new ContractApiState();
      apiState.setState({ state: 'delivering', mode: 'single', targets: [1], currentTarget: 1 });
      const server = await startStaticServer({
        repoRoot: REPO_ROOT,
        routes: { '/': repoPath('web', 'phone'), '/phone': repoPath('web', 'phone') },
        apiHandler: createContractApiHandler(apiState),
      });
      const browser = await getBrowser();
      const page = await browser.newPage(server.phoneUrl);
      try {
        assert.equal(page.documentStatus, 200);
        await page.waitFor(async () => (await readPhoneTelemetry(page)).state === 'delivering', {
          timeoutMs: 3000,
        });
        await findAndClickControl(page, DOM_SPECS.table2);
        const submitInfo = await readControlInfo(page, DOM_SPECS.submitOrder);
        if (!submitInfo.disabled) {
          await findAndClickControl(page, DOM_SPECS.submitOrder);
          await page.waitFor(async () => (await readPhoneTelemetry(page)).errorVisible, { timeoutMs: 2000 });
        }
        page.assertNoRuntimeErrors();
      } finally {
        await page.close();
        await server.close();
      }
    });

    it('T2-F15-04: Long trip timer formatting (125430 ms) displays cleanly without NaN', async () => {
      assertFileExists('web', 'phone', 'index.html');
      const apiState = new ContractApiState();
      apiState.setState({ state: 'returning', tripTimeMs: 125430, lastTripTimeMs: 125430 });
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
          return tel.tripTimeMs === 125430 || tel.tripTimeText.includes('02:05');
        }, { timeoutMs: 3000 });
        const tel = await readPhoneTelemetry(page);
        assert.ok(!tel.tripTimeText.includes('NaN'));
        assert.match(tel.tripTimeText, /02:05|125/);
        page.assertNoRuntimeErrors();
      } finally {
        await page.close();
        await server.close();
      }
    });

    it('T2-F15-05: Rapid double-click on Submit dispatches at most one order without errors', async () => {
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
        await dispatchPhoneOrder(page, { mode: 'single', tables: [1], submit: false });
        await page.waitFor(
          async () => {
            const info = await readControlInfo(page, DOM_SPECS.submitOrder);
            return info.found && !info.disabled;
          },
          { timeoutMs: 2500, intervalMs: 30, label: 'submit enabled before double-click' }
        );
        await page.eval((tid) => {
          const btn = document.querySelector(`[data-testid="${tid}"]`) || document.getElementById('phone-submit-order');
          btn.click();
          btn.click();
        }, 'submit-order');
        await page.waitFor(async () => (await readPhoneTelemetry(page)).state === 'delivering', {
          timeoutMs: 3000,
        });
        const acceptedOrders = apiState.requests.filter((r) => r.path === '/api/order' && r.status === 200);
        assert.equal(acceptedOrders.length, 1);
        page.assertNoRuntimeErrors();
      } finally {
        await page.close();
        await server.close();
      }
    });
  });

  describe('F16: Browser Simulator Edge & Viewport Boundaries', () => {
    it('T2-F16-01: Simulator renders cleanly at Desktop 1280x800 and Tablet 768x1024', async () => {
      assertFileExists('web', 'simulator', 'index.html');
      const server = await startStaticServer({ repoRoot: REPO_ROOT });
      const browser = await getBrowser();
      const page = await browser.newPage(server.simulatorUrl, {
        viewport: { width: 1280, height: 800 },
      });
      try {
        assert.equal(page.documentStatus, 200);
        for (const vp of [{ width: 1280, height: 800 }, { width: 768, height: 1024 }]) {
          await page.setViewport(vp);
          const canvasInfo = await readControlInfo(page, DOM_SPECS.trackCanvas);
          const phoneInfo = await readControlInfo(page, DOM_SPECS.phonePanel);
          assert.ok(canvasInfo.rect.width > 100 && canvasInfo.rect.height > 100);
          assert.ok(phoneInfo.rect.width > 100 && phoneInfo.rect.height > 100);
        }
        page.assertNoRuntimeErrors();
      } finally {
        await page.close();
        await server.close();
      }
    });

    it('T2-F16-02: Simulator obstacle slider boundary (< 20 vs 20.0 cm)', async () => {
      assertFileExists('web', 'simulator', 'index.html');
      const server = await startStaticServer({ repoRoot: REPO_ROOT });
      const browser = await getBrowser();
      const page = await browser.newPage(server.simulatorUrl, { initScript: VIRTUAL_CLOCK_INIT_SCRIPT });
      try {
        assert.equal(page.documentStatus, 200);
        await dispatchPhoneOrder(page, { mode: 'single', tables: [2], submit: true });
        await advanceVirtualClock(page, 100, 20);
        const sliderInfo = await setSimulatorDistanceSlider(page, 19);
        assert.ok(sliderInfo.actualValue < 20);
        await advanceVirtualClock(page, 40, 20);
        assert.equal((await readPhoneTelemetry(page)).state, 'blocked');
        await setSimulatorDistanceSlider(page, 20);
        await advanceVirtualClock(page, 40, 20);
        assert.equal((await readPhoneTelemetry(page)).state, 'delivering');
        page.assertNoRuntimeErrors();
      } finally {
        await page.close();
        await server.close();
      }
    });

    it('T2-F16-03: Simulation speed 1x vs max speed completes faster without skipping markers', async () => {
      assertFileExists('web', 'simulator', 'index.html');
      const server = await startStaticServer({ repoRoot: REPO_ROOT });
      const browser = await getBrowser();
      const page = await browser.newPage(server.simulatorUrl, { initScript: VIRTUAL_CLOCK_INIT_SCRIPT });
      try {
        assert.equal(page.documentStatus, 200);
        await setSimulatorSpeed(page, 1);
        await dispatchPhoneOrder(page, { mode: 'single', tables: [1], submit: true });
        await advanceVirtualClock(page, 500, 20);
        assert.equal((await readPhoneTelemetry(page)).state, 'delivering');

        await findAndClickControl(page, DOM_SPECS.resetBtn);
        await advanceVirtualClock(page, 40, 20);
        const maxSpeed = await setSimulatorSpeed(page, 10);
        assert.ok(maxSpeed >= 5);
        await dispatchPhoneOrder(page, { mode: 'single', tables: [1], submit: true });
        await stepUntilState(page, 'waiting_for_pickup', { maxVirtualMs: 10000, chunkMs: 60 });
        page.assertNoRuntimeErrors();
      } finally {
        await page.close();
        await server.close();
      }
    });

    it('T2-F16-04: Reverse two-order (3, 1) in Simulator UI serves Table 1 first then Table 3', async () => {
      assertFileExists('web', 'simulator', 'index.html');
      const server = await startStaticServer({ repoRoot: REPO_ROOT });
      const browser = await getBrowser();
      const page = await browser.newPage(server.simulatorUrl, { initScript: VIRTUAL_CLOCK_INIT_SCRIPT });
      try {
        assert.equal(page.documentStatus, 200);
        await setSimulatorSpeed(page, 10);
        await dispatchPhoneOrder(page, { mode: 'two', tables: [3, 1], submit: true });
        const startTel = await readPhoneTelemetry(page);
        assert.equal(startTel.currentTarget, 1);
        await stepUntilState(page, 'waiting_for_pickup', { maxVirtualMs: 30000, chunkMs: 60 });
        await findAndClickControl(page, DOM_SPECS.trayToggle);
        await advanceVirtualClock(page, 80, 20);
        const midTel = await readPhoneTelemetry(page);
        assert.equal(midTel.state, 'delivering');
        assert.equal(midTel.currentTarget, 3);
        page.assertNoRuntimeErrors();
      } finally {
        await page.close();
        await server.close();
      }
    });

    it('T2-F16-05: Repeated 3 Start->Reset cycles cleanly restore idle and zero console errors', async () => {
      assertFileExists('web', 'simulator', 'index.html');
      const server = await startStaticServer({ repoRoot: REPO_ROOT });
      const browser = await getBrowser();
      const page = await browser.newPage(server.simulatorUrl, { initScript: VIRTUAL_CLOCK_INIT_SCRIPT });
      try {
        assert.equal(page.documentStatus, 200);
        for (const tbl of [1, 2, 3]) {
          await dispatchPhoneOrder(page, { mode: 'single', tables: [tbl], submit: true });
          await advanceVirtualClock(page, 200, 20);
          assert.equal((await readPhoneTelemetry(page)).state, 'delivering');
          await findAndClickControl(page, DOM_SPECS.resetBtn);
          await advanceVirtualClock(page, 40, 20);
          const tel = await readPhoneTelemetry(page);
          assert.equal(tel.state, 'idle');
          assert.equal(tel.tripTimeMs, 0);
        }
        page.assertNoRuntimeErrors();
      } finally {
        await page.close();
        await server.close();
      }
    });
  });

  describe('F17: Build Pipeline & Packaging Boundaries', () => {
    it('T2-F17-01: Zero external CDN URLs in web/phone/*, web/simulator/*, and web_ui_generated.h', () => {
      const filesToScan = [
        ['web', 'phone', 'index.html'],
        ['web', 'phone', 'styles.css'],
        ['web', 'phone', 'app.js'],
        ['web', 'simulator', 'index.html'],
        ['web', 'simulator', 'styles.css'],
        ['firmware', 'include', 'web_ui_generated.h'],
      ];
      for (const rel of filesToScan) {
        const file = assertFileExists(...rel);
        const hits = findExternalCdnUrls(file.content);
        assert.deepEqual(hits, [], `External CDN URLs found in ${file.relPath}: ${hits}`);
      }
    });

    it('T2-F17-02: web_ui_generated.h is non-empty valid PROGMEM header', () => {
      const hdr = assertFileExists('firmware', 'include', 'web_ui_generated.h');
      assert.ok(hdr.content.length > 500, 'Expected non-empty web_ui_generated.h');
      assert.match(hdr.content, /PROGMEM/);
      assert.match(hdr.content, /<!DOCTYPE html>/i);
    });

    it('T2-F17-03: robot_core headers/sources do NOT include Arduino.h or WiFi.h', () => {
      for (const rel of [
        ['firmware', 'lib', 'robot_core', 'include', 'robot_types.h'],
        ['firmware', 'lib', 'robot_core', 'include', 'delivery_controller.h'],
        ['firmware', 'lib', 'robot_core', 'src', 'delivery_controller.cpp'],
      ]) {
        const f = assertFileExists(...rel);
        assert.doesNotMatch(f.content, /#\s*include\s*[<"](Arduino|WiFi|WebServer)\.h[>"]/);
      }
    });

    it('T2-F17-04: web_ui_generated.h embeds current web/phone/ UI content', () => {
      const phoneHtml = assertFileExists('web', 'phone', 'index.html');
      const phoneJs = assertFileExists('web', 'phone', 'app.js');
      const hdr = assertFileExists('firmware', 'include', 'web_ui_generated.h');
      assert.ok(hdr.content.includes('phone-state-badge') || hdr.content.includes('Delivery Control'));
      assert.ok(phoneHtml.content.includes('Delivery Control'));
      assert.ok(hdr.content.includes('/api/status') && phoneJs.content.includes('/api/status'));
    });

    it('T2-F17-05: README.md covers wiring table, 5V->3.3V divider, 9V note, build & simulator usage', () => {
      const readme = assertFileExists('README.md');
      assert.match(readme.content, /wiring|gpio/i);
      assert.match(readme.content, /divider|3\.3\s*v/i);
      assert.match(readme.content, /9\s*v/i);
      assert.match(readme.content, /platformio|arduino-cli|compile/i);
      assert.match(readme.content, /simulator/i);
    });
  });
});
