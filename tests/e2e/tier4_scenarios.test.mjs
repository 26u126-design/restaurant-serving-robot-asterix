import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';
import { after, describe, it } from 'node:test';
import { EdgeBrowser } from './lib/cdp_client.mjs';
import {
  advanceVirtualClock,
  assertFileExists,
  checkHalGpio3435InputOnly,
  checkNoBlockingLoopDelay,
  checkPulseInTimeoutGuard,
  collectFirmwareConstants,
  dispatchPhoneOrder,
  DOM_SPECS,
  findAndClickControl,
  findExternalCdnUrls,
  getCanvasSignature,
  probeCompilerToolchain,
  readControlInfo,
  readPhoneTelemetry,
  REFERENCE_PINS,
  REPO_ROOT,
  repoPath,
  resolveCppConstant,
  ROBOT_STATES,
  setSimulatorDistanceSlider,
  setSimulatorSpeed,
  stepUntilState,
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

describe('Tier 4 — Real-World E2E Application Scenarios (T4-01 .. T4-09)', () => {
  after(async () => {
    if (sharedBrowser) {
      await sharedBrowser.close();
      sharedBrowser = null;
    }
  });

  it('T4-01: Full Single-Order Rush Service (Table 2 + Tray Lift + Kitchen Return)', async () => {
    assertFileExists('web', 'simulator', 'index.html');
    const server = await startStaticServer({ repoRoot: REPO_ROOT });
    const browser = await getBrowser();
    const page = await browser.newPage(server.simulatorUrl, { initScript: VIRTUAL_CLOCK_INIT_SCRIPT });
    try {
      assert.equal(page.documentStatus, 200);
      await setSimulatorSpeed(page, 10);
      assert.equal((await readPhoneTelemetry(page)).state, 'idle');

      const canvasStart = await getCanvasSignature(page);
      await dispatchPhoneOrder(page, { mode: 'single', tables: [2], submit: true });
      await advanceVirtualClock(page, 100, 20);
      assert.equal((await readPhoneTelemetry(page)).state, 'delivering');

      await stepUntilState(page, 'arrived', { maxVirtualMs: 30000, chunkMs: 40 });
      const canvasArrived = await getCanvasSignature(page);
      assert.notEqual(canvasArrived.dataUrl, canvasStart.dataUrl);

      await stepUntilState(page, 'waiting_for_pickup', { maxVirtualMs: 5000, chunkMs: 40 });
      await findAndClickControl(page, DOM_SPECS.trayToggle);
      await stepUntilState(page, 'returning', { maxVirtualMs: 2000, chunkMs: 40 });
      await stepUntilState(page, 'idle', { maxVirtualMs: 30000, chunkMs: 60 });

      const finalTel = await readPhoneTelemetry(page);
      assert.equal(finalTel.state, 'idle');
      assert.ok(finalTel.lastTripTimeMs > 0, `Expected lastTripTimeMs > 0, got ${finalTel.lastTripTimeMs}`);
      page.assertNoRuntimeErrors();
    } finally {
      await page.close();
      await server.close();
    }
  });

  it('T4-02: Two-Order Multi-Table Lunch Service with Reverse Input (3, 1) & Trip Telemetry', async () => {
    assertFileExists('web', 'simulator', 'index.html');
    const server = await startStaticServer({ repoRoot: REPO_ROOT });
    const browser = await getBrowser();
    const page = await browser.newPage(server.simulatorUrl, { initScript: VIRTUAL_CLOCK_INIT_SCRIPT });
    try {
      assert.equal(page.documentStatus, 200);
      await setSimulatorSpeed(page, 10);
      await dispatchPhoneOrder(page, { mode: 'two', tables: [3, 1], submit: true });
      const startTel = await readPhoneTelemetry(page);
      assert.equal(startTel.state, 'delivering');
      assert.equal(startTel.currentTarget, 1, 'Reverse input (3,1) must serve Table 1 first');

      // Stop 1: Table 1
      await stepUntilState(page, 'waiting_for_pickup', { maxVirtualMs: 30000, chunkMs: 60 });
      await findAndClickControl(page, DOM_SPECS.trayToggle); // lift tray
      await advanceVirtualClock(page, 60, 20);
      await findAndClickControl(page, DOM_SPECS.trayToggle); // reload tray before Table 3

      const leg2Tel = await readPhoneTelemetry(page);
      assert.equal(leg2Tel.state, 'delivering');
      assert.equal(leg2Tel.currentTarget, 3);

      // Stop 2: Table 3
      await stepUntilState(page, 'waiting_for_pickup', { maxVirtualMs: 30000, chunkMs: 60 });
      await findAndClickControl(page, DOM_SPECS.trayToggle);
      await stepUntilState(page, 'returning', { maxVirtualMs: 2000, chunkMs: 40 });
      await stepUntilState(page, 'idle', { maxVirtualMs: 40000, chunkMs: 60 });

      const doneTel = await readPhoneTelemetry(page);
      assert.equal(doneTel.state, 'idle');
      assert.ok(doneTel.lastTripTimeMs > 0);
      page.assertNoRuntimeErrors();
    } finally {
      await page.close();
      await server.close();
    }
  });

  it('T4-03: Crowded Aisle Obstacle BLOCKED -> 5s Wait -> Excuse-Me Beep -> Resume -> Delivery', async () => {
    assertFileExists('web', 'simulator', 'index.html');
    const server = await startStaticServer({ repoRoot: REPO_ROOT });
    const browser = await getBrowser();
    const page = await browser.newPage(server.simulatorUrl, { initScript: VIRTUAL_CLOCK_INIT_SCRIPT });
    try {
      assert.equal(page.documentStatus, 200);
      await setSimulatorSpeed(page, 10);
      await dispatchPhoneOrder(page, { mode: 'single', tables: [2], submit: true });
      await advanceVirtualClock(page, 120, 20);

      await setSimulatorDistanceSlider(page, 12);
      await advanceVirtualClock(page, 40, 20);
      assert.equal((await readPhoneTelemetry(page)).state, 'blocked');

      // Wait >= 5s simulated time (at 10x speed, 600ms virtual = 6000ms simulated)
      await advanceVirtualClock(page, 600, 20);
      const blockedTel = await readPhoneTelemetry(page);
      assert.equal(blockedTel.state, 'blocked');
      assert.match(blockedTel.buzzerText, /EXCUSE_ME.*beeps:\s*[1-9]/i);

      await setSimulatorDistanceSlider(page, 120);
      await advanceVirtualClock(page, 40, 20);
      assert.equal((await readPhoneTelemetry(page)).state, 'delivering');

      await stepUntilState(page, 'waiting_for_pickup', { maxVirtualMs: 30000, chunkMs: 60 });
      await findAndClickControl(page, DOM_SPECS.trayToggle);
      await stepUntilState(page, 'idle', { maxVirtualMs: 30000, chunkMs: 60 });
      page.assertNoRuntimeErrors();
    } finally {
      await page.close();
      await server.close();
    }
  });

  it('T4-04: Track Slip-Off FAILSAFE (> 1s Line Loss) -> Phone Reset -> Clean Recovery & New Order', async () => {
    assertFileExists('web', 'simulator', 'index.html');
    const server = await startStaticServer({ repoRoot: REPO_ROOT });
    const browser = await getBrowser();
    const page = await browser.newPage(server.simulatorUrl, { initScript: VIRTUAL_CLOCK_INIT_SCRIPT });
    try {
      assert.equal(page.documentStatus, 200);
      await setSimulatorSpeed(page, 10);
      await dispatchPhoneOrder(page, { mode: 'single', tables: [2], submit: true });
      await advanceVirtualClock(page, 100, 20);

      await findAndClickControl(page, DOM_SPECS.lineLossInject);
      await stepUntilState(page, 'failsafe', { maxVirtualMs: 5000, chunkMs: 40 });

      await findAndClickControl(page, DOM_SPECS.table1);
      const submitDuringFs = await readControlInfo(page, DOM_SPECS.submitOrder);
      assert.equal(submitDuringFs.disabled, true, 'Cannot submit order while in failsafe');

      // Clear line loss toggle & press Reset
      await findAndClickControl(page, DOM_SPECS.lineLossInject);
      await findAndClickControl(page, DOM_SPECS.resetBtn);
      await advanceVirtualClock(page, 40, 20);
      assert.equal((await readPhoneTelemetry(page)).state, 'idle');

      // Clean recovery & fresh Table 1 order
      await dispatchPhoneOrder(page, { mode: 'single', tables: [1], submit: true });
      await stepUntilState(page, 'waiting_for_pickup', { maxVirtualMs: 30000, chunkMs: 60 });
      await findAndClickControl(page, DOM_SPECS.trayToggle);
      await stepUntilState(page, 'idle', { maxVirtualMs: 30000, chunkMs: 60 });
      assert.ok((await readPhoneTelemetry(page)).lastTripTimeMs > 0);
      page.assertNoRuntimeErrors();
    } finally {
      await page.close();
      await server.close();
    }
  });

  it('T4-05: Unattended Table 20s Pickup Timeout Auto-Return (tray kept LOW)', async () => {
    assertFileExists('web', 'simulator', 'index.html');
    const server = await startStaticServer({ repoRoot: REPO_ROOT });
    const browser = await getBrowser();
    const page = await browser.newPage(server.simulatorUrl, { initScript: VIRTUAL_CLOCK_INIT_SCRIPT });
    try {
      assert.equal(page.documentStatus, 200);
      await setSimulatorSpeed(page, 10);
      await dispatchPhoneOrder(page, { mode: 'single', tables: [1], submit: true });
      await stepUntilState(page, 'waiting_for_pickup', { maxVirtualMs: 30000, chunkMs: 60 });

      // Do NOT lift tray; advance through 20s pickup timeout (at 10x speed ~2.1s virtual)
      await stepUntilState(page, 'returning', { maxVirtualMs: 10000, chunkMs: 60 });
      await stepUntilState(page, 'idle', { maxVirtualMs: 30000, chunkMs: 60 });
      assert.ok((await readPhoneTelemetry(page)).lastTripTimeMs >= 20000);
      page.assertNoRuntimeErrors();
    } finally {
      await page.close();
      await server.close();
    }
  });

  it('T4-06: Phone-Only Mobile Workflow (375x812 + Contract 2 API + 7 States + Reset)', async () => {
    assertFileExists('web', 'phone', 'index.html');
    const apiState = new ContractApiState();
    const server = await startStaticServer({
      repoRoot: REPO_ROOT,
      routes: { '/': repoPath('web', 'phone'), '/phone': repoPath('web', 'phone') },
      apiHandler: createContractApiHandler(apiState),
    });
    const browser = await getBrowser();
    const page = await browser.newPage(server.phoneUrl, {
      viewport: { width: 375, height: 812, mobile: true },
    });
    try {
      assert.equal(page.documentStatus, 200);
      const overflow = await page.eval(() => document.documentElement.scrollWidth > window.innerWidth);
      assert.equal(overflow, false, 'Mobile viewport should have zero horizontal overflow');

      await dispatchPhoneOrder(page, { mode: 'single', tables: [3], submit: true });
      await page.waitFor(async () => (await readPhoneTelemetry(page)).state === 'delivering', { timeoutMs: 3000 });

      // Direct Contract 2 409 Conflict verification via page fetch
      const conflictRes = await page.eval(async () => {
        const res = await fetch('/api/order', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ mode: 'single', tables: [1] }),
        });
        return { status: res.status, data: await res.json() };
      });
      assert.equal(conflictRes.status, 409);

      for (const s of ROBOT_STATES) {
        apiState.setState({ state: s, tripTimeMs: 9500 });
        await page.waitFor(async () => (await readPhoneTelemetry(page)).state === s, { timeoutMs: 3000 });
      }

      await findAndClickControl(page, DOM_SPECS.resetBtn);
      await page.waitFor(async () => (await readPhoneTelemetry(page)).state === 'idle', { timeoutMs: 3000 });
      page.assertNoRuntimeErrors();
    } finally {
      await page.close();
      await server.close();
    }
  });

  it('T4-07: Full Kitchen-to-Table-3-and-Back Endurance Run', async () => {
    assertFileExists('web', 'simulator', 'index.html');
    const server = await startStaticServer({ repoRoot: REPO_ROOT });
    const browser = await getBrowser();
    const page = await browser.newPage(server.simulatorUrl, { initScript: VIRTUAL_CLOCK_INIT_SCRIPT });
    try {
      assert.equal(page.documentStatus, 200);
      await setSimulatorSpeed(page, 10);
      await dispatchPhoneOrder(page, { mode: 'single', tables: [3], submit: true });
      await stepUntilState(page, 'waiting_for_pickup', { maxVirtualMs: 40000, chunkMs: 60 });
      const atTable3 = await readPhoneTelemetry(page);
      assert.equal(atTable3.markersCrossed, '3');

      await findAndClickControl(page, DOM_SPECS.trayToggle);
      await stepUntilState(page, 'idle', { maxVirtualMs: 40000, chunkMs: 60 });
      const backAtKitchen = await readPhoneTelemetry(page);
      assert.equal(backAtKitchen.state, 'idle');
      assert.ok(backAtKitchen.lastTripTimeMs > 0);
      page.assertNoRuntimeErrors();
    } finally {
      await page.close();
      await server.close();
    }
  });

  it('T4-08: Two-Order Mixed Incident Run (Short Obstacle -> T1 -> Line-Loss Reset -> Retry)', async () => {
    assertFileExists('web', 'simulator', 'index.html');
    const server = await startStaticServer({ repoRoot: REPO_ROOT });
    const browser = await getBrowser();
    const page = await browser.newPage(server.simulatorUrl, { initScript: VIRTUAL_CLOCK_INIT_SCRIPT });
    try {
      assert.equal(page.documentStatus, 200);
      await setSimulatorSpeed(page, 10);
      await dispatchPhoneOrder(page, { mode: 'two', tables: [1, 2], submit: true });
      await advanceVirtualClock(page, 100, 20);

      // Short < 5s obstacle then clear
      await findAndClickControl(page, DOM_SPECS.obstacleInject);
      await advanceVirtualClock(page, 200, 20);
      assert.equal((await readPhoneTelemetry(page)).state, 'blocked');
      await findAndClickControl(page, DOM_SPECS.obstacleInject);
      await advanceVirtualClock(page, 40, 20);
      assert.equal((await readPhoneTelemetry(page)).state, 'delivering');

      // Serve Table 1
      await stepUntilState(page, 'waiting_for_pickup', { maxVirtualMs: 30000, chunkMs: 60 });
      await findAndClickControl(page, DOM_SPECS.trayToggle);
      await advanceVirtualClock(page, 60, 20);
      await findAndClickControl(page, DOM_SPECS.trayToggle);

      // Line loss before Table 2 -> failsafe -> reset -> clean retry
      await findAndClickControl(page, DOM_SPECS.lineLossInject);
      await stepUntilState(page, 'failsafe', { maxVirtualMs: 5000, chunkMs: 40 });
      await findAndClickControl(page, DOM_SPECS.lineLossInject);
      await findAndClickControl(page, DOM_SPECS.resetBtn);
      await advanceVirtualClock(page, 40, 20);
      assert.equal((await readPhoneTelemetry(page)).state, 'idle');

      await dispatchPhoneOrder(page, { mode: 'single', tables: [1], submit: true });
      await stepUntilState(page, 'waiting_for_pickup', { maxVirtualMs: 30000, chunkMs: 60 });
      await findAndClickControl(page, DOM_SPECS.trayToggle);
      await stepUntilState(page, 'idle', { maxVirtualMs: 30000, chunkMs: 60 });
      page.assertNoRuntimeErrors();
    } finally {
      await page.close();
      await server.close();
    }
  });

  it('T4-09: Firmware Hardware, Web Header, Documentation & Build Integration Audit', () => {
    assertFileExists('firmware', 'platformio.ini');
    assertFileExists('firmware', 'firmware.ino');
    assertFileExists('firmware', 'include', 'pins.h');
    assertFileExists('firmware', 'include', 'hal_esp32.h');
    const hal = assertFileExists('firmware', 'src', 'hal_esp32.cpp');
    const main = assertFileExists('firmware', 'src', 'main.cpp');
    assertFileExists('firmware', 'include', 'web_server.h');
    const srv = assertFileExists('firmware', 'src', 'web_server.cpp');
    const hdr = assertFileExists('firmware', 'include', 'web_ui_generated.h');
    const phoneHtml = assertFileExists('web', 'phone', 'index.html');
    const readme = assertFileExists('README.md');
    assertFileExists('scripts', 'build_web_header.mjs');

    const map = collectFirmwareConstants();
    for (const key of Object.keys(REFERENCE_PINS)) {
      assert.equal(resolveCppConstant(map, [key, `PIN_${key}`]), REFERENCE_PINS[key]);
    }
    assert.ok(checkHalGpio3435InputOnly(hal.content).ok);
    assert.ok(checkPulseInTimeoutGuard(hal.content).ok);
    assert.ok(checkNoBlockingLoopDelay(main.content, hal.content).ok);
    for (const route of ['/', '/api/status', '/api/order', '/api/reset']) {
      assert.ok(srv.content.includes(route));
    }
    assert.match(hdr.content, /PROGMEM/);
    assert.deepEqual(findExternalCdnUrls(phoneHtml.content), []);
    assert.deepEqual(findExternalCdnUrls(hdr.content), []);
    assert.match(readme.content, /3\.3\s*V/i);

    const tools = probeCompilerToolchain();
    assert.ok(tools.length > 0, 'Expected compiler toolchain installed for full firmware build audit');

    const gpp = tools.find((t) => t.name === 'g++' || t.name === 'clang++');
    if (gpp) {
      const outBin = path.join(REPO_ROOT, 'tests', 'e2e', '.tmp_t4_audit.exe');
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
        assert.equal(res.status, 0, res.stderr || res.stdout);
        const runRes = spawnSync(outBin, [], { encoding: 'utf8', timeout: 15000, windowsHide: true });
        assert.equal(runRes.status, 0, runRes.stderr || runRes.stdout);
      } finally {
        if (fs.existsSync(outBin)) fs.rmSync(outBin, { force: true });
      }
    }
  });
});
