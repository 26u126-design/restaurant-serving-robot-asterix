import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';

export const DEFAULT_EDGE_PATH =
  process.env.EDGE_PATH ||
  'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe';

function delay(ms) {
  return new Promise((resolve) => setTimeout(resolve, ms));
}

function isLocalhostUrl(rawUrl) {
  if (!rawUrl) return true;
  if (
    rawUrl.startsWith('data:') ||
    rawUrl.startsWith('blob:') ||
    rawUrl.startsWith('about:') ||
    rawUrl.startsWith('chrome:') ||
    rawUrl.startsWith('edge:')
  ) {
    return true;
  }
  try {
    const parsed = new URL(rawUrl);
    if (parsed.protocol !== 'http:' && parsed.protocol !== 'https:') {
      return true;
    }
    return (
      parsed.hostname === '127.0.0.1' ||
      parsed.hostname === 'localhost' ||
      parsed.hostname === '[::1]'
    );
  } catch {
    return false;
  }
}

function formatRemoteObject(arg) {
  if (!arg) return '';
  if (Object.prototype.hasOwnProperty.call(arg, 'value')) {
    return typeof arg.value === 'string' ? arg.value : JSON.stringify(arg.value);
  }
  if (arg.description) return arg.description;
  return arg.type || '';
}

function formatExceptionDetails(details) {
  if (!details) return 'Unknown runtime exception';
  const exc = details.exception;
  const desc = exc && (exc.description || exc.value);
  return desc ? String(desc) : details.text || 'Uncaught exception';
}

export class PageSession {
  constructor(browser, targetId, sessionId, browserContextId) {
    this.browser = browser;
    this.targetId = targetId;
    this.sessionId = sessionId;
    this.browserContextId = browserContextId;
    this.closed = false;

    this.consoleMessages = [];
    this.consoleErrors = [];
    this.pageExceptions = [];
    this.networkFailures = [];
    this.externalRequests = [];
    this.documentStatus = null;
    this.loadCount = 0;
    this._loadWaiters = [];
    this._requestsById = new Map();
  }

  waitForLoad(minLoadCount = 1, timeoutMs = 15000) {
    if (this.loadCount >= minLoadCount) {
      return Promise.resolve();
    }
    return new Promise((resolve, reject) => {
      const timer = setTimeout(() => {
        const idx = this._loadWaiters.indexOf(entry);
        if (idx !== -1) this._loadWaiters.splice(idx, 1);
        reject(new Error(`Timed out after ${timeoutMs}ms waiting for Page.loadEventFired`));
      }, timeoutMs);
      const entry = {
        minLoadCount,
        resolve: () => {
          clearTimeout(timer);
          resolve();
        },
      };
      this._loadWaiters.push(entry);
    });
  }

  _handleEvent(method, params) {
    if (method === 'Page.loadEventFired') {
      this.loadCount += 1;
      for (let i = this._loadWaiters.length - 1; i >= 0; i--) {
        const w = this._loadWaiters[i];
        if (this.loadCount >= w.minLoadCount) {
          this._loadWaiters.splice(i, 1);
          w.resolve();
        }
      }
      return;
    }

    if (method === 'Runtime.consoleAPICalled') {
      const text = (params.args || []).map(formatRemoteObject).join(' ').trim();
      const entry = { type: params.type, text, timestamp: params.timestamp };
      this.consoleMessages.push(entry);
      if (params.type === 'error') {
        this.consoleErrors.push(entry);
      }
      return;
    }

    if (method === 'Runtime.exceptionThrown') {
      const text = formatExceptionDetails(params.exceptionDetails);
      this.pageExceptions.push({
        text,
        lineNumber: params.exceptionDetails?.lineNumber,
        columnNumber: params.exceptionDetails?.columnNumber,
      });
      return;
    }

    if (method === 'Network.requestWillBeSent') {
      const url = params.request?.url || '';
      this._requestsById.set(params.requestId, {
        url,
        type: params.type || 'Other',
      });
      if (!isLocalhostUrl(url)) {
        this.externalRequests.push({
          url,
          type: params.type || 'Other',
          method: params.request?.method || 'GET',
        });
      }
      return;
    }

    if (method === 'Network.responseReceived') {
      if (params.type === 'Document' && this.documentStatus === null) {
        const status = params.response?.status;
        if (typeof status === 'number') {
          this.documentStatus = status;
        }
      }
      return;
    }

    if (method === 'Network.loadingFailed') {
      const reqInfo = this._requestsById.get(params.requestId) || {};
      if (!params.canceled) {
        this.networkFailures.push({
          url: reqInfo.url || '',
          type: params.type || reqInfo.type || 'Other',
          errorText: params.errorText || 'loadingFailed',
        });
      }
    }
  }

  async send(method, params = {}, timeoutMs = 10000) {
    return this.browser.send(method, params, this.sessionId, timeoutMs);
  }

  async setViewport(viewport) {
    if (!viewport) return;
    await this.send('Emulation.setDeviceMetricsOverride', {
      width: viewport.width,
      height: viewport.height,
      deviceScaleFactor: viewport.deviceScaleFactor ?? 1,
      mobile: Boolean(viewport.mobile),
    });
  }

  async eval(fnOrExpr, ...args) {
    const expression =
      typeof fnOrExpr === 'function'
        ? `(${fnOrExpr.toString()})(...${JSON.stringify(args)})`
        : String(fnOrExpr);

    const res = await this.send('Runtime.evaluate', {
      expression,
      returnByValue: true,
      awaitPromise: true,
    });

    if (res.exceptionDetails) {
      throw new Error(`Page eval error: ${formatExceptionDetails(res.exceptionDetails)}`);
    }
    return res.result ? res.result.value : undefined;
  }

  async waitFor(predicateFnOrExpr, options = {}) {
    const {
      timeoutMs = 5000,
      intervalMs = 40,
      label = 'condition',
      args = [],
    } = options;
    const deadline = Date.now() + timeoutMs;
    let lastValue;
    let lastError = null;

    const isNodeFn =
      typeof predicateFnOrExpr === 'function' &&
      (predicateFnOrExpr.constructor.name === 'AsyncFunction' ||
        /\b(page|apiState|readPhoneTelemetry|readControlInfo)\b/.test(
          predicateFnOrExpr.toString()
        ));

    while (Date.now() <= deadline) {
      try {
        lastValue = isNodeFn
          ? await predicateFnOrExpr(...args)
          : await this.eval(predicateFnOrExpr, ...args);
        if (lastValue) {
          return lastValue;
        }
        lastError = null;
      } catch (err) {
        lastError = err;
      }
      await delay(intervalMs);
    }

    const detail = lastError
      ? `last error: ${lastError.message}`
      : `last observed value: ${JSON.stringify(lastValue)}`;
    throw new Error(`Timed out after ${timeoutMs}ms waiting for ${label} (${detail})`);
  }

  async click(selector) {
    const result = await this.eval((sel) => {
      const el = document.querySelector(sel);
      if (!el) return { found: false };
      if (typeof el.scrollIntoView === 'function') {
        el.scrollIntoView({ block: 'center', inline: 'center' });
      }
      const disabled = Boolean(el.disabled);
      el.click();
      return { found: true, disabled };
    }, selector);
    if (!result?.found) {
      throw new Error(`Element not found for click: ${selector}`);
    }
    return result;
  }

  async setInput(selector, value) {
    const result = await this.eval(
      (sel, val) => {
        const el = document.querySelector(sel);
        if (!el) return { found: false };
        el.value = String(val);
        el.dispatchEvent(new Event('input', { bubbles: true }));
        el.dispatchEvent(new Event('change', { bubbles: true }));
        return { found: true, actualValue: el.value };
      },
      selector,
      value
    );
    if (!result?.found) {
      throw new Error(`Input element not found: ${selector}`);
    }
    return result;
  }

  async selectOption(selector, value) {
    const result = await this.eval(
      (sel, val) => {
        const el = document.querySelector(sel);
        if (!el) return { found: false };
        el.value = String(val);
        el.dispatchEvent(new Event('input', { bubbles: true }));
        el.dispatchEvent(new Event('change', { bubbles: true }));
        return { found: true, actualValue: el.value };
      },
      selector,
      value
    );
    if (!result?.found) {
      throw new Error(`Select element not found: ${selector}`);
    }
    return result;
  }

  assertNoRuntimeErrors(options = {}) {
    const { allowExternal = false } = options;
    assert.deepEqual(
      this.consoleErrors,
      [],
      `Expected zero console.error logs, got: ${JSON.stringify(this.consoleErrors)}`
    );
    assert.deepEqual(
      this.pageExceptions,
      [],
      `Expected zero uncaught page exceptions, got: ${JSON.stringify(this.pageExceptions)}`
    );
    assert.deepEqual(
      this.networkFailures,
      [],
      `Expected zero network loading failures, got: ${JSON.stringify(this.networkFailures)}`
    );
    if (!allowExternal) {
      assert.deepEqual(
        this.externalRequests,
        [],
        `Expected zero external CDN/network requests, got: ${JSON.stringify(this.externalRequests)}`
      );
    }
  }

  async close() {
    if (this.closed) return;
    this.closed = true;
    this.browser._sessions.delete(this.sessionId);
    try {
      await this.browser.send(
        'Target.disposeBrowserContext',
        { browserContextId: this.browserContextId },
        undefined,
        2000
      );
    } catch {
      // Ignore during browser teardown
    }
  }
}

export class EdgeBrowser {
  constructor(proc, ws, userDataDir, launchOptions = {}) {
    this.proc = proc;
    this.ws = ws;
    this.userDataDir = userDataDir;
    this._launchOptions = launchOptions;
    this._hasNavigated = false;
    this._nextId = 1;
    this._pending = new Map();
    this._sessions = new Map();
    this._closed = false;

    this._bindTransport();
  }

  _bindTransport() {
    this._onMessage = (event) => {
      let msg;
      try {
        msg = JSON.parse(String(event.data));
      } catch {
        return;
      }

      if (msg.id !== undefined) {
        const entry = this._pending.get(msg.id);
        if (!entry) return;
        clearTimeout(entry.timer);
        this._pending.delete(msg.id);
        if (msg.error) {
          entry.reject(
            new Error(`CDP ${entry.method} failed: ${msg.error.message || JSON.stringify(msg.error)}`)
          );
        } else {
          entry.resolve(msg.result || {});
        }
        return;
      }

      if (msg.sessionId) {
        const session = this._sessions.get(msg.sessionId);
        if (session) {
          session._handleEvent(msg.method, msg.params || {});
        }
      }
    };

    this._onClose = () => {
      for (const [, entry] of this._pending) {
        clearTimeout(entry.timer);
        entry.reject(new Error(`CDP WebSocket closed before ${entry.method} completed`));
      }
      this._pending.clear();
    };

    this.ws.addEventListener('message', this._onMessage);
    this.ws.addEventListener('close', this._onClose);

    this._signalCleanup = () => {
      this._syncEmergencyCleanup();
    };
    process.once('exit', this._signalCleanup);
    process.once('SIGINT', this._signalCleanup);
    process.once('SIGTERM', this._signalCleanup);
  }

  _syncEmergencyCleanup() {
    if (this._closed) return;
    this._closed = true;
    try {
      this.proc.kill('SIGKILL');
    } catch {
      // ignore
    }
    try {
      fs.rmSync(this.userDataDir, { recursive: true, force: true });
    } catch {
      // ignore
    }
  }

  static async _spawnEdgeAndConnect(options = {}) {
    const {
      edgePath = DEFAULT_EDGE_PATH,
      headless = true,
      timeoutMs = 15000,
    } = options;

    if (!fs.existsSync(edgePath)) {
      throw new Error(`Microsoft Edge executable not found at: ${edgePath}`);
    }

    const userDataDir = fs.mkdtempSync(path.join(os.tmpdir(), 'robot-e2e-edge-'));
    const args = [
      ...(headless ? ['--headless=new'] : []),
      '--remote-debugging-port=0',
      `--user-data-dir=${userDataDir}`,
      '--no-first-run',
      '--no-default-browser-check',
      '--disable-gpu',
      '--no-sandbox',
      '--no-proxy-server',
      '--disable-extensions',
      '--disable-background-networking',
      '--disable-component-extensions-with-background-pages',
      '--disable-features=NetworkServiceSandbox,WinHttpProxyResolver',
      'about:blank',
    ];

    const proc = spawn(edgePath, args, {
      stdio: ['ignore', 'pipe', 'pipe'],
      windowsHide: true,
    });

    let stderrText = '';
    const wsUrl = await new Promise((resolve, reject) => {
      const timer = setTimeout(() => {
        try {
          proc.kill('SIGKILL');
        } catch {
          // ignore
        }
        try {
          fs.rmSync(userDataDir, { recursive: true, force: true });
        } catch {
          // ignore
        }
        reject(new Error(`Timed out waiting for Edge DevTools WebSocket. Stderr:\n${stderrText}`));
      }, timeoutMs);

      const onData = (chunk) => {
        const text = chunk.toString('utf8');
        stderrText += text;
        const match = stderrText.match(/DevTools listening on (ws:\/\/[^\s]+)/);
        if (match) {
          clearTimeout(timer);
          proc.stderr.off('data', onData);
          proc.stdout.off('data', onData);
          proc.off('exit', onExit);
          resolve(match[1]);
        }
      };

      const onExit = (code, signal) => {
        clearTimeout(timer);
        try {
          fs.rmSync(userDataDir, { recursive: true, force: true });
        } catch {
          // ignore
        }
        reject(
          new Error(
            `Edge exited prematurely (code=${code}, signal=${signal}). Stderr:\n${stderrText}`
          )
        );
      };

      proc.stderr.on('data', onData);
      proc.stdout.on('data', onData);
      proc.once('exit', onExit);
      proc.once('error', (err) => {
        clearTimeout(timer);
        reject(err);
      });
    });

    const ws = new WebSocket(wsUrl);
    try {
      await new Promise((resolve, reject) => {
        const timer = setTimeout(() => reject(new Error('Timed out connecting to Edge WebSocket')), 15000);
        ws.addEventListener(
          'open',
          () => {
            clearTimeout(timer);
            resolve();
          },
          { once: true }
        );
        ws.addEventListener(
          'error',
          (err) => {
            clearTimeout(timer);
            reject(new Error(`Edge WebSocket error: ${err.message || 'unknown'}`));
          },
          { once: true }
        );
      });
    } catch (err) {
      try {
        ws.close();
      } catch {
        // ignore
      }
      try {
        proc.kill('SIGKILL');
      } catch {
        // ignore
      }
      try {
        fs.rmSync(userDataDir, { recursive: true, force: true });
      } catch {
        // ignore
      }
      throw err;
    }

    return { proc, ws, userDataDir };
  }

  static async launch(options = {}) {
    const { proc, ws, userDataDir } = await EdgeBrowser._spawnEdgeAndConnect(options);
    return new EdgeBrowser(proc, ws, userDataDir, options);
  }

  async _relaunch() {
    process.off('exit', this._signalCleanup);
    process.off('SIGINT', this._signalCleanup);
    process.off('SIGTERM', this._signalCleanup);
    for (const session of [...this._sessions.values()]) {
      session.closed = true;
      this._sessions.delete(session.sessionId);
    }
    try {
      this.ws.removeEventListener('message', this._onMessage);
      this.ws.removeEventListener('close', this._onClose);
      if (this.ws.readyState === WebSocket.OPEN) {
        this.ws.send(JSON.stringify({ id: this._nextId++, method: 'Browser.close', params: {} }));
        this.ws.close();
      }
    } catch {
      // ignore
    }
    if (this.proc.exitCode === null && this.proc.signalCode === null) {
      try {
        this.proc.kill('SIGKILL');
      } catch {
        // ignore
      }
    }
    for (let i = 0; i < 15; i++) {
      try {
        fs.rmSync(this.userDataDir, { recursive: true, force: true });
        if (!fs.existsSync(this.userDataDir)) break;
      } catch {
        // retry
      }
      await delay(50);
    }

    const fresh = await EdgeBrowser._spawnEdgeAndConnect(this._launchOptions);
    this.proc = fresh.proc;
    this.ws = fresh.ws;
    this.userDataDir = fresh.userDataDir;
    this._closed = false;
    this._hasNavigated = false;
    this._pending.clear();
    this._sessions.clear();
    this._bindTransport();
  }

  send(method, params = {}, sessionId = undefined, timeoutMs = 10000) {
    if (this._closed || this.ws.readyState !== WebSocket.OPEN) {
      return Promise.reject(new Error(`Cannot send ${method}: CDP WebSocket is not open`));
    }
    const id = this._nextId++;
    const payload = { id, method, params };
    if (sessionId) payload.sessionId = sessionId;

    return new Promise((resolve, reject) => {
      const timer = setTimeout(() => {
        this._pending.delete(id);
        reject(new Error(`CDP timeout after ${timeoutMs}ms for ${method}`));
      }, timeoutMs);
      this._pending.set(id, { resolve, reject, timer, method });
      this.ws.send(JSON.stringify(payload));
    });
  }

  async _openPageAttempt(url, options = {}) {
    const { viewport, initScript, timeoutMs = 15000 } = options;

    const { browserContextId } = await this.send('Target.createBrowserContext', {
      disposeOnDetach: true,
    });

    let session = null;
    try {
      if (initScript) {
        const { targetId } = await this.send('Target.createTarget', {
          url: 'about:blank',
          browserContextId,
        });
        const { sessionId } = await this.send('Target.attachToTarget', {
          targetId,
          flatten: true,
        });

        session = new PageSession(this, targetId, sessionId, browserContextId);
        this._sessions.set(sessionId, session);

        await session.send('Runtime.enable');
        await session.send('Page.enable');
        await session.send('Network.enable');
        if (viewport) {
          await session.setViewport(viewport);
        }

        await session.send('Page.addScriptToEvaluateOnNewDocument', {
          source: initScript,
        });

        const nextLoad = session.loadCount + 1;
        const loadPromise = session.waitForLoad(nextLoad, timeoutMs);
        await session.send('Runtime.evaluate', {
          expression: `window.location.replace(${JSON.stringify(url)});`,
          returnByValue: true,
        });
        await loadPromise;
      } else {
        const { targetId } = await this.send('Target.createTarget', {
          url,
          browserContextId,
        });
        const { sessionId } = await this.send('Target.attachToTarget', {
          targetId,
          flatten: true,
        });

        session = new PageSession(this, targetId, sessionId, browserContextId);
        this._sessions.set(sessionId, session);

        await session.send('Runtime.enable');
        await session.send('Page.enable');
        await session.send('Network.enable');
        if (viewport) {
          await session.setViewport(viewport);
        }
      }

      await session.waitFor(
        () =>
          window.location.href !== 'about:blank' &&
          document.readyState === 'complete',
        { timeoutMs, intervalMs: 30, label: `navigation to ${url}` }
      );

      // Wait briefly for Network.responseReceived documentStatus if navigation just completed
      if (session.documentStatus === null) {
        const statusDeadline = Date.now() + 500;
        while (session.documentStatus === null && Date.now() < statusDeadline) {
          await delay(15);
        }
      }
      if (session.documentStatus === null) {
        const probe = await session.eval(async () => {
          const nav = performance.getEntriesByType('navigation')[0];
          if (nav && typeof nav.responseStatus === 'number' && nav.responseStatus > 0) {
            return nav.responseStatus;
          }
          try {
            const res = await fetch(window.location.href, { method: 'GET', cache: 'no-store' });
            return res.status;
          } catch {
            return null;
          }
        });
        if (typeof probe === 'number') {
          session.documentStatus = probe;
        }
      }

      this._hasNavigated = true;
      return session;
    } catch (err) {
      if (session) {
        await session.close();
      } else {
        await this.send('Target.disposeBrowserContext', { browserContextId }, undefined, 2000).catch(() => {});
      }
      throw err;
    }
  }

  async newPage(url, options = {}) {
    const maxAttempts = this._hasNavigated ? 1 : 3;
    let lastError;
    for (let attempt = 1; attempt <= maxAttempts; attempt++) {
      const attemptTimeout = this._hasNavigated
        ? (options.timeoutMs ?? 15000)
        : Math.min(options.timeoutMs ?? 15000, 6500);
      try {
        return await this._openPageAttempt(url, { ...options, timeoutMs: attemptTimeout });
      } catch (err) {
        lastError = err;
        const msg = String(err?.message || '');
        const recoverable =
          msg.includes('Timed out') ||
          msg.includes('CDP WebSocket') ||
          msg.includes('CDP timeout');
        if (attempt < maxAttempts && recoverable) {
          await this._relaunch();
          continue;
        }
        throw err;
      }
    }
    throw lastError;
  }

  async close() {
    if (this._closed) return;
    this._closed = true;

    process.off('exit', this._signalCleanup);
    process.off('SIGINT', this._signalCleanup);
    process.off('SIGTERM', this._signalCleanup);

    for (const session of [...this._sessions.values()]) {
      session.closed = true;
      this._sessions.delete(session.sessionId);
    }

    if (this.ws.readyState === WebSocket.OPEN) {
      try {
        const id = this._nextId++;
        await new Promise((resolve) => {
          const timer = setTimeout(resolve, 2000);
          this._pending.set(id, {
            method: 'Browser.close',
            timer,
            resolve: () => {
              clearTimeout(timer);
              resolve();
            },
            reject: () => {
              clearTimeout(timer);
              resolve();
            },
          });
          this.ws.send(JSON.stringify({ id, method: 'Browser.close', params: {} }));
        });
      } catch {
        // ignore
      }
      try {
        this.ws.close();
      } catch {
        // ignore
      }
    }

    if (this.proc.exitCode === null && this.proc.signalCode === null) {
      await new Promise((resolve) => {
        const timer = setTimeout(() => {
          try {
            this.proc.kill('SIGKILL');
          } catch {
            // ignore
          }
          resolve();
        }, 2000);
        this.proc.once('exit', () => {
          clearTimeout(timer);
          resolve();
        });
      });
    }

    for (let i = 0; i < 25; i++) {
      try {
        fs.rmSync(this.userDataDir, { recursive: true, force: true });
        if (!fs.existsSync(this.userDataDir)) break;
      } catch {
        // retry after Edge releases file locks
      }
      await delay(80);
    }
  }
}
