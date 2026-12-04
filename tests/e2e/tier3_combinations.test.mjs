import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
import { after, describe, it } from 'node:test';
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
  loadRobotFsm,
  normalizeEnumName,
  readPhoneTelemetry,
  REFERENCE_PINS,
  REPO_ROOT,
  repoPath,
  resolveCppConstant,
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

describe('Tier 3 — Cross-Feature Pairwise Combinations (T3-01 .. T3-20)', () => {
  after(async () => {
    if (sharedBrowser) {
      await sharedBrowser.close();
      sharedBrowser = null;
    }
  });

  it('T3-01: BLOCKED during DELIVERING resumes DELIVERING preserving markersCrossed=1 -> Table 2', async () => {
    const fsmMod = await loadRobotFsm();
    const h = createFsmHarness(fsmMod);
    assert.equal(h.ctrl.startSingleOrder(2, 0), true);
    let t = h.advance(0, 100, 20).endMs;
    t = h.passMarker(t, { holdMs: 520, clearMs: 140 }).endMs;
    assert.equal(h.status().markersCrossed, 1);

    t = h.advance(t, 40, 20, () => ({ distanceCm: 15.0 })).endMs;
    assert.equal(h.status().state, 'blocked');
    t = h.advance(t, 1000, 50, () => ({ distanceCm: 15.0 })).endMs;

    h.tick({ nowMs: t + 20, irLeftBlack: true, irRightBlack: false, distanceCm: 100.0, trayReleased: false });
    assert.equal(h.status().state, 'delivering');
    assert.equal(h.status().markersCrossed, 1);

    t = h.passMarker(t + 20, { holdMs: 520, clearMs: 0 }).endMs;
    assert.equal(h.status().state, 'arrived');
    assert.equal(h.status().markersCrossed, 2);
  });

  it('T3-02: BLOCKED during RETURNING resumes RETURNING preserving returnMarkersRemaining=1 -> Kitchen IDLE', async () => {
    const fsmMod = await loadRobotFsm();
    const h = createFsmHarness(fsmMod);
    h.ctrl.startSingleOrder(2, 0);
    let t = h.advance(0, 100, 20).endMs;
    t = h.passMarker(t, { holdMs: 520, clearMs: 140 }).endMs;
    t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
    t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
    t = h.advance(t, 40, 20, () => ({ irLeftBlack: true, irRightBlack: true, trayReleased: true })).endMs;
    t = h.advance(t, THRESHOLDS.TURN_MIN_MS + 40, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
    t = h.passMarker(t, { holdMs: 520, clearMs: 140 }).endMs;
    assert.equal(h.status().state, 'returning');
    assert.equal(h.status().returnMarkersRemaining, 1);

    t = h.advance(t, 40, 20, () => ({ distanceCm: 15.0 })).endMs;
    assert.equal(h.status().state, 'blocked');
    h.tick({ nowMs: t + 20, irLeftBlack: true, irRightBlack: false, distanceCm: 100.0, trayReleased: false });
    assert.equal(h.status().state, 'returning');
    assert.equal(h.status().returnMarkersRemaining, 1);

    t = h.passMarker(t + 20, { holdMs: 520, clearMs: 140 }).endMs;
    assert.equal(h.status().state, 'idle');
  });

  it('T3-03: Obstacle clears BEFORE 5s beep (4s block) -> 0 beeps & immediate resume', async () => {
    const fsmMod = await loadRobotFsm();
    const h = createFsmHarness(fsmMod);
    h.ctrl.startSingleOrder(1, 0);
    let t = h.advance(0, 100, 20).endMs;
    t = h.advance(t, 20, 20, () => ({ distanceCm: 12.0 })).endMs;
    t = h.advance(t, 4000, 100, () => ({ distanceCm: 12.0 })).endMs;
    assert.equal(h.status().blockedBeepCount, 0);
    assert.notEqual(normalizeEnumName(h.lastOutput.buzzerMode), 'EXCUSE_ME');
    const out = h.tick({ nowMs: t + 20, irLeftBlack: true, irRightBlack: false, distanceCm: 50.0, trayReleased: false });
    assert.equal(h.status().state, 'delivering');
    assert.equal(normalizeEnumName(out.buzzerMode), 'NONE');
  });

  it('T3-04: Obstacle clears AFTER 5s beep (6s block) -> 1 beep & clean resume', async () => {
    const fsmMod = await loadRobotFsm();
    const h = createFsmHarness(fsmMod);
    h.ctrl.startSingleOrder(1, 0);
    let t = h.advance(0, 100, 20).endMs;
    t = h.advance(t, 20, 20, () => ({ distanceCm: 12.0 })).endMs;
    t = h.advance(t, 6000, 100, () => ({ distanceCm: 12.0 })).endMs;
    assert.equal(h.status().blockedBeepCount, 1);
    const out = h.tick({ nowMs: t + 20, irLeftBlack: true, irRightBlack: false, distanceCm: 50.0, trayReleased: false });
    assert.equal(h.status().state, 'delivering');
    assert.equal(normalizeEnumName(out.buzzerMode), 'NONE');
  });

  it('T3-05: Two-order [1,3]: obstacle on leg 1 + tray lift at T1 + 20s timeout at T3 -> Kitchen IDLE', async () => {
    const fsmMod = await loadRobotFsm();
    const h = createFsmHarness(fsmMod);
    h.ctrl.startTwoOrder(1, 3, 0);
    let t = h.advance(0, 100, 20).endMs;
    // Obstacle on leg 1
    t = h.advance(t, 500, 50, () => ({ distanceCm: 12.0 })).endMs;
    assert.equal(h.status().state, 'blocked');
    t = h.advance(t, 40, 20, () => ({ distanceCm: 120.0 })).endMs;
    assert.equal(h.status().state, 'delivering');
    // Arrive T1 -> tray lift
    t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
    t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
    t = h.advance(t, 40, 20, () => ({ irLeftBlack: true, irRightBlack: true, trayReleased: true })).endMs;
    assert.equal(h.status().state, 'delivering');
    assert.equal(h.status().currentTarget, 3);
    // Continue to T3
    t = h.advance(t, 120, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
    while (h.status().markersCrossed < 3) {
      t = h.passMarker(t, { holdMs: 520, clearMs: 140 }).endMs;
      if (h.status().state === 'arrived') break;
    }
    t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
    assert.equal(h.status().state, 'waiting_for_pickup');
    // 20s timeout
    t = h.advance(t, 20000, 200, () => ({ irLeftBlack: true, irRightBlack: true, trayReleased: false })).endMs;
    assert.equal(h.status().state, 'returning');
    // Return 3 markers to Kitchen
    t = h.advance(t, THRESHOLDS.TURN_MIN_MS + 40, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
    while (h.status().state === 'returning') {
      t = h.passMarker(t, { holdMs: 520, clearMs: 140 }).endMs;
    }
    assert.equal(h.status().state, 'idle');
  });

  it('T3-06: BLOCKED pauses lineLossMs timer (700ms line loss + 2000ms blocked stays BLOCKED)', async () => {
    const fsmMod = await loadRobotFsm();
    const h = createFsmHarness(fsmMod);
    h.ctrl.startSingleOrder(1, 0);
    let t = h.advance(0, 100, 20).endMs;
    t = h.advance(t, 700, 20, () => ({ irLeftBlack: false, irRightBlack: false })).endMs;
    assert.equal(h.status().state, 'delivering');
    t = h.advance(t, 2000, 100, () => ({ irLeftBlack: false, irRightBlack: false, distanceCm: 10.0 })).endMs;
    assert.equal(h.status().state, 'blocked');
    h.tick({ nowMs: t + 20, irLeftBlack: true, irRightBlack: false, distanceCm: 100.0, trayReleased: false });
    assert.equal(h.status().state, 'delivering');
  });

  it('T3-07: FAILSAFE recovery via Reset -> 409 rejected before reset, 200 accepted after reset', async () => {
    const simModPath = assertFileExists('web', 'simulator', 'sim_engine.js').fullPath;
    assertFileExists('web', 'simulator', 'robot_fsm.js');
    const require = createRequire(import.meta.url);
    delete require.cache[require.resolve(simModPath)];
    const { SimulatorEngine } = require(simModPath);
    const sim = new SimulatorEngine();

    assert.equal(sim.postOrder({ mode: 'single', tables: [1] }).status, 200);
    sim.setLineLossForced(true);
    for (let i = 0; i < 65; i++) sim.stepRealMs(20);
    assert.equal(sim.getStatus().state, 'failsafe');
    assert.equal(sim.postOrder({ mode: 'single', tables: [2] }).status, 409);

    const resetRes = sim.postReset();
    assert.equal(resetRes.status, 200);
    assert.equal(resetRes.data.state, 'idle');
    const nextOrder = sim.postOrder({ mode: 'single', tables: [2] });
    assert.equal(nextOrder.status, 200);
    assert.equal(nextOrder.data.state, 'delivering');
  });

  it('T3-08: ARRIVED chime -> WAITING_FOR_PICKUP DOUBLE_BLINK_WAIT -> RETURNING SLOW_BLINK_ACTIVE', async () => {
    const fsmMod = await loadRobotFsm();
    const h = createFsmHarness(fsmMod);
    h.ctrl.startSingleOrder(1, 0);
    let t = h.advance(0, 100, 20).endMs;
    t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
    assert.equal(h.status().state, 'arrived');
    assert.equal(normalizeEnumName(h.lastOutput.buzzerMode), 'ARRIVED_CHIME');
    t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
    assert.equal(h.status().state, 'waiting_for_pickup');
    assert.equal(normalizeEnumName(h.lastOutput.ledMode), 'DOUBLE_BLINK_WAIT');
    const outRet = h.tick({ nowMs: t + 20, irLeftBlack: true, irRightBlack: true, distanceCm: 120, trayReleased: true });
    assert.equal(h.status().state, 'returning');
    assert.equal(normalizeEnumName(outRet.ledMode), 'SLOW_BLINK_ACTIVE');
  });

  it('T3-09: Return 180-deg turnaround marker guard prevents false immediate decrement at Table 2', async () => {
    const fsmMod = await loadRobotFsm();
    const h = createFsmHarness(fsmMod);
    h.ctrl.startSingleOrder(2, 0);
    let t = h.advance(0, 100, 20).endMs;
    t = h.passMarker(t, { holdMs: 520, clearMs: 140 }).endMs;
    t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
    t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
    t = h.advance(t, 40, 20, () => ({ irLeftBlack: true, irRightBlack: true, trayReleased: true })).endMs;
    assert.equal(h.status().state, 'returning');
    assert.equal(h.status().returnMarkersRemaining, 2);
    // Still over/turning near Table 2 marker during TURN_MIN_MS
    t = h.advance(t, 700, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
    assert.equal(h.status().returnMarkersRemaining, 2);
  });

  it('T3-10: Phone UI + Simulator state sync in Edge CDP (order -> move -> obstacle -> blocked)', async () => {
    assertFileExists('web', 'simulator', 'index.html');
    const server = await startStaticServer({ repoRoot: REPO_ROOT });
    const browser = await getBrowser();
    const page = await browser.newPage(server.simulatorUrl, { initScript: VIRTUAL_CLOCK_INIT_SCRIPT });
    try {
      assert.equal(page.documentStatus, 200);
      await setSimulatorSpeed(page, 10);
      await dispatchPhoneOrder(page, { mode: 'single', tables: [2], submit: true });
      await advanceVirtualClock(page, 100, 20);
      assert.equal((await readPhoneTelemetry(page)).state, 'delivering');
      await findAndClickControl(page, DOM_SPECS.obstacleInject);
      await advanceVirtualClock(page, 40, 20);
      assert.equal((await readPhoneTelemetry(page)).state, 'blocked');
      page.assertNoRuntimeErrors();
    } finally {
      await page.close();
      await server.close();
    }
  });

  it('T3-11: web_ui_generated.h parity with web/phone/ HTML, CSS, and JS', () => {
    const html = assertFileExists('web', 'phone', 'index.html');
    const js = assertFileExists('web', 'phone', 'app.js');
    const hdr = assertFileExists('firmware', 'include', 'web_ui_generated.h');
    assert.ok(hdr.content.includes('Delivery Control') && html.content.includes('Delivery Control'));
    assert.ok(hdr.content.includes('/api/order') && js.content.includes('/api/order'));
    assert.ok(hdr.content.includes('/api/reset') && js.content.includes('/api/reset'));
  });

  it('T3-12: Reverse two-order (3, 1) completes and preserves lastTripTimeMs across next trip', async () => {
    const fsmMod = await loadRobotFsm();
    const h = createFsmHarness(fsmMod);
    assert.equal(h.ctrl.startTwoOrder(3, 1, 0), true);
    assert.deepEqual(h.status().targets, [1, 3]);
    let t = h.advance(0, 100, 20).endMs;
    t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs; // Table 1
    t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
    t = h.advance(t, 40, 20, () => ({ irLeftBlack: true, irRightBlack: true, trayReleased: true })).endMs;
    t = h.advance(t, 120, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
    while (h.status().markersCrossed < 3) {
      t = h.passMarker(t, { holdMs: 520, clearMs: 140 }).endMs;
      if (h.status().state === 'arrived') break;
    }
    t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
    t = h.advance(t, 40, 20, () => ({ irLeftBlack: true, irRightBlack: true, trayReleased: true })).endMs;
    t = h.advance(t, THRESHOLDS.TURN_MIN_MS + 40, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
    while (h.status().state === 'returning') {
      t = h.passMarker(t, { holdMs: 520, clearMs: 140 }).endMs;
    }
    const firstDuration = h.status().lastTripTimeMs;
    assert.ok(firstDuration > 0);
    h.ctrl.startSingleOrder(1, t + 100);
    assert.equal(h.status().lastTripTimeMs, firstDuration);
    assert.equal(h.status().tripTimeMs, 0);
  });

  it('T3-13: pulseIn==0 noise spikes during differential steering never trigger BLOCKED', async () => {
    const fsmMod = await loadRobotFsm();
    const h = createFsmHarness(fsmMod);
    h.ctrl.startSingleOrder(1, 0);
    let t = 0;
    for (let i = 0; i < 10; i++) {
      t += 20;
      const out = h.tick({
        nowMs: t,
        irLeftBlack: i % 2 === 0,
        irRightBlack: i % 2 === 1,
        distanceCm: i % 3 === 0 ? 0.0 : 120.0,
        trayReleased: false,
      });
      assert.equal(h.status().state, 'delivering');
      assert.ok(out.leftMotor > 0 && out.rightMotor > 0);
    }
  });

  it('T3-14: Sub-500ms tape glitch (300ms) during DELIVERING does not false-count Table 1', async () => {
    const fsmMod = await loadRobotFsm();
    const h = createFsmHarness(fsmMod);
    h.ctrl.startSingleOrder(2, 0);
    let t = h.advance(0, 100, 20).endMs;
    // 300ms glitch
    t = h.advance(t, 300, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
    t = h.advance(t, 140, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
    assert.equal(h.status().markersCrossed, 0);
    // Two real 500ms+ markers
    t = h.passMarker(t, { holdMs: 520, clearMs: 140 }).endMs;
    assert.equal(h.status().markersCrossed, 1);
    t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
    assert.equal(h.status().markersCrossed, 2);
    assert.equal(h.status().state, 'arrived');
  });

  it('T3-15: Two-order [1, 2] complete lifecycle with ARRIVED dwell and 2-marker return', async () => {
    const fsmMod = await loadRobotFsm();
    const h = createFsmHarness(fsmMod);
    assert.equal(h.ctrl.startTwoOrder(1, 2, 0), true);
    let t = h.advance(0, 100, 20).endMs;
    t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
    assert.equal(h.status().state, 'arrived');
    t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
    t = h.advance(t, 40, 20, () => ({ irLeftBlack: true, irRightBlack: true, trayReleased: true })).endMs;
    assert.equal(h.status().state, 'delivering');
    assert.equal(h.status().currentTarget, 2);
    t = h.advance(t, 120, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
    t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
    assert.equal(h.status().state, 'arrived');
    t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
    t = h.advance(t, 40, 20, () => ({ irLeftBlack: true, irRightBlack: true, trayReleased: true })).endMs;
    assert.equal(h.status().state, 'returning');
    assert.equal(h.status().returnMarkersRemaining, 2);
    t = h.advance(t, THRESHOLDS.TURN_MIN_MS + 40, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
    t = h.passMarker(t, { holdMs: 520, clearMs: 140 }).endMs;
    t = h.passMarker(t, { holdMs: 520, clearMs: 140 }).endMs;
    assert.equal(h.status().state, 'idle');
  });

  it('T3-16: Hardware pins + HAL non-blocking integration check across pins.h, hal_esp32.cpp, main.cpp', () => {
    assertFileExists('firmware', 'include', 'pins.h');
    const hal = assertFileExists('firmware', 'src', 'hal_esp32.cpp');
    const main = assertFileExists('firmware', 'src', 'main.cpp');
    const map = collectFirmwareConstants();
    for (const key of Object.keys(REFERENCE_PINS)) {
      assert.equal(resolveCppConstant(map, [key, `PIN_${key}`]), REFERENCE_PINS[key]);
    }
    assert.ok(checkHalGpio3435InputOnly(hal.content).ok);
    assert.ok(checkPulseInTimeoutGuard(hal.content).ok);
    assert.ok(checkNoBlockingLoopDelay(main.content, hal.content).ok);
  });

  it('T3-17: HTTP GET / serves functional Phone UI with /api/status, /api/order, /api/reset round-trip', async () => {
    assertFileExists('web', 'phone', 'index.html');
    const apiState = new ContractApiState();
    const server = await startStaticServer({
      repoRoot: REPO_ROOT,
      routes: { '/': repoPath('web', 'phone') },
      apiHandler: createContractApiHandler(apiState),
    });
    const browser = await getBrowser();
    const page = await browser.newPage(`${server.baseUrl}/`);
    try {
      assert.equal(page.documentStatus, 200);
      await dispatchPhoneOrder(page, { mode: 'single', tables: [3], submit: true });
      await page.waitFor(async () => (await readPhoneTelemetry(page)).state === 'delivering', { timeoutMs: 3000 });
      await findAndClickControl(page, DOM_SPECS.resetBtn);
      await page.waitFor(async () => (await readPhoneTelemetry(page)).state === 'idle', { timeoutMs: 3000 });
      assert.ok(apiState.requests.some((r) => r.path === '/api/status'));
      assert.ok(apiState.requests.some((r) => r.path === '/api/order'));
      assert.ok(apiState.requests.some((r) => r.path === '/api/reset'));
      page.assertNoRuntimeErrors();
    } finally {
      await page.close();
      await server.close();
    }
  });

  it('T3-18: FAILSAFE during RETURNING preserves lastTripTimeMs & resets cleanly for trip 3', async () => {
    const fsmMod = await loadRobotFsm();
    const h = createFsmHarness(fsmMod);
    // Trip 1
    h.ctrl.startSingleOrder(1, 0);
    let t = h.advance(0, 100, 20).endMs;
    t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
    t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
    t = h.advance(t, 40, 20, () => ({ irLeftBlack: true, irRightBlack: true, trayReleased: true })).endMs;
    t = h.advance(t, THRESHOLDS.TURN_MIN_MS + 40, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
    t = h.passMarker(t, { holdMs: 520, clearMs: 140 }).endMs;
    assert.equal(h.status().state, 'idle');
    const trip1Duration = h.status().lastTripTimeMs;
    assert.ok(trip1Duration > 0);

    // Trip 2 -> FAILSAFE in RETURNING
    h.ctrl.startSingleOrder(1, t + 20);
    t = h.advance(t + 20, 100, 20).endMs;
    t = h.passMarker(t, { holdMs: 520, clearMs: 0 }).endMs;
    t = h.advance(t, 500, 20, () => ({ irLeftBlack: true, irRightBlack: true })).endMs;
    t = h.advance(t, 40, 20, () => ({ irLeftBlack: true, irRightBlack: true, trayReleased: true })).endMs;
    t = h.advance(t, THRESHOLDS.TURN_MIN_MS + 40, 20, () => ({ irLeftBlack: true, irRightBlack: false })).endMs;
    t = h.advance(t, 1100, 20, () => ({ irLeftBlack: false, irRightBlack: false })).endMs;
    assert.equal(h.status().state, 'failsafe');
    assert.equal(h.status().lastTripTimeMs, trip1Duration);

    // Reset -> ready for trip 3
    h.ctrl.reset(t + 20);
    assert.equal(h.status().state, 'idle');
    assert.equal(h.ctrl.startSingleOrder(2, t + 40), true);
  });

  it('T3-19: BLOCKED >= 10s simulated wait in Simulator UI shows >= 2 beeps & blocked status', async () => {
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
      // 1100ms at 10x speed = 11000ms simulated blocked time
      await advanceVirtualClock(page, 1100, 20);
      const tel = await readPhoneTelemetry(page);
      assert.equal(tel.state, 'blocked');
      assert.match(tel.buzzerText, /beeps:\s*[2-9]/i);
      page.assertNoRuntimeErrors();
    } finally {
      await page.close();
      await server.close();
    }
  });

  it('T3-20: Dual-environment C++ robot_types.h & JS robot_fsm.js Contract 1 threshold parity', async () => {
    const types = assertFileExists('firmware', 'lib', 'robot_core', 'include', 'robot_types.h');
    const fsmMod = await loadRobotFsm();
    const map = collectFirmwareConstants();

    const h = createFsmHarness(fsmMod);
    const jsCfg = h.ctrl.config || fsmMod.DEFAULT_CONFIG || {};
    assert.equal(resolveCppConstant(map, ['markerDebounceMs', 'MARKER_DEBOUNCE_MS']), jsCfg.MARKER_DEBOUNCE_MS ?? 500);
    assert.equal(resolveCppConstant(map, ['obstacleThresholdCm', 'OBSTACLE_THRESHOLD_CM']), jsCfg.OBSTACLE_THRESHOLD_CM ?? 20);
    assert.equal(resolveCppConstant(map, ['blockedWaitMs', 'BLOCKED_WAIT_MS']), jsCfg.BLOCKED_WAIT_MS ?? 5000);
    assert.equal(resolveCppConstant(map, ['pickupTimeoutMs', 'PICKUP_TIMEOUT_MS']), jsCfg.PICKUP_TIMEOUT_MS ?? 20000);
    assert.equal(resolveCppConstant(map, ['lineLossFailsafeMs', 'LINE_LOSS_FAILSAFE_MS']), jsCfg.LINE_LOSS_FAILSAFE_MS ?? 1000);
    assert.equal(resolveCppConstant(map, ['arrivedDwellMs', 'ARRIVED_DWELL_MS']), jsCfg.ARRIVED_DWELL_MS ?? 500);
    assert.ok(types.content.includes('waiting_for_pickup'));
  });
});
