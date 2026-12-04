#pragma once

#ifdef ARDUINO
#include <pgmspace.h>
#else
#ifndef PROGMEM
#define PROGMEM
#endif
#endif

static const char PHONE_UI_HTML[] PROGMEM = R"RAW_HTML_DELIM(<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Serving Robot Control</title>
  <link rel="icon" href="data:,">
  <style>
:root {
  --bg: #0b111b;
  --surface: #131c2b;
  --surface-2: #1a263a;
  --border: #293852;
  --text: #eef3fb;
  --muted: #93a4be;
  --accent: #3b82f6;
  --accent-hi: #60a5fa;
  --ok: #10b981;
  --warn: #f59e0b;
  --danger: #ef4444;
  --info: #06b6d4;
}

* { box-sizing: border-box; }

body {
  margin: 0;
  font-family: system-ui, -apple-system, Segoe UI, Roboto, sans-serif;
  background: radial-gradient(circle at 15% 0%, #162238 0%, var(--bg) 55%);
  background-color: var(--bg);
  color: var(--text);
  line-height: 1.4;
  min-height: 100vh;
}

.phone-shell {
  max-width: 520px;
  margin: 0 auto;
  padding: 14px;
  display: flex;
  flex-direction: column;
  gap: 12px;
}

.phone-header {
  display: flex;
  justify-content: space-between;
  align-items: flex-start;
  gap: 10px;
  padding: 4px 2px;
}

.eyebrow {
  margin: 0;
  font-size: 0.72rem;
  letter-spacing: 0.08em;
  text-transform: uppercase;
  color: var(--accent-hi);
  font-weight: 700;
}

h1 {
  margin: 2px 0 0;
  font-size: 1.35rem;
}

h2 {
  margin: 0 0 10px;
  font-size: 0.95rem;
  color: var(--muted);
  text-transform: uppercase;
  letter-spacing: 0.05em;
}

.status-cluster {
  display: flex;
  flex-direction: column;
  align-items: flex-end;
  gap: 6px;
}

.conn-pill, .state-badge {
  display: inline-block;
  padding: 4px 10px;
  border-radius: 999px;
  font-size: 0.76rem;
  font-weight: 700;
  border: 1px solid var(--border);
  background: var(--surface-2);
}

.conn-pill[data-conn="online"] { color: #6ee7b7; border-color: #065f46; background: #064e3b; }
.conn-pill[data-conn="connecting"] { color: #fcd34d; border-color: #78350f; background: #451a03; }
.conn-pill[data-conn="offline"] { color: #fca5a5; border-color: #7f1d1d; background: #450a0a; }

.state-badge { font-size: 0.85rem; padding: 5px 12px; }
.state-badge[data-state="idle"] { color: #cbd5e1; border-color: #475569; }
.state-badge[data-state="delivering"] { color: #93c5fd; border-color: #1d4ed8; background: #1e3a8a; }
.state-badge[data-state="arrived"] { color: #6ee7b7; border-color: #047857; background: #064e3b; }
.state-badge[data-state="waiting_for_pickup"] { color: #67e8f9; border-color: #0e7490; background: #164e63; }
.state-badge[data-state="returning"] { color: #c4b5fd; border-color: #6d28d9; background: #4c1d95; }
.state-badge[data-state="blocked"] { color: #fde68a; border-color: #b45309; background: #78350f; }
.state-badge[data-state="failsafe"] { color: #fecaca; border-color: #b91c1c; background: #7f1d1d; }

.card {
  background: linear-gradient(180deg, rgba(26, 38, 58, 0.72) 0%, var(--surface) 100%);
  border: 1px solid var(--border);
  border-radius: 14px;
  padding: 15px;
  box-shadow: 0 10px 26px rgba(0, 0, 0, 0.28);
}

.section-head {
  display: flex;
  justify-content: space-between;
  align-items: baseline;
  gap: 8px;
  flex-wrap: wrap;
  margin-bottom: 10px;
}

.section-head h2 { margin: 0; }
.summary-text { font-size: 0.82rem; color: var(--accent-hi); font-weight: 600; }

.mode-row, .table-row, .action-row {
  display: grid;
  gap: 8px;
  margin-top: 8px;
}

.mode-row { grid-template-columns: 1fr 1fr; margin-top: 0; }
.table-row { grid-template-columns: repeat(3, 1fr); }
.action-row { grid-template-columns: 2fr 1fr; margin-top: 12px; }

.btn {
  min-height: 46px;
  padding: 10px 12px;
  border-radius: 10px;
  border: 1px solid var(--border);
  background: var(--surface-2);
  color: var(--text);
  font-size: 0.92rem;
  font-weight: 600;
  cursor: pointer;
  transition: transform 0.12s ease, border-color 0.15s ease, box-shadow 0.15s ease, background 0.15s ease;
}

.btn:hover:not(:disabled) {
  border-color: var(--accent-hi);
  transform: translateY(-1px);
}

.btn:active:not(:disabled) {
  transform: translateY(0);
}

.btn:disabled { opacity: 0.45; cursor: not-allowed; }
.btn-toggle[aria-pressed="true"],
.btn-table[aria-pressed="true"] {
  background: linear-gradient(135deg, #2563eb 0%, #1d4ed8 100%);
  border-color: var(--accent-hi);
  color: #fff;
  box-shadow: 0 0 0 2px rgba(96, 165, 250, 0.25);
}

.btn-primary {
  background: linear-gradient(135deg, #10b981 0%, #059669 100%);
  border-color: #34d399;
  color: #052e16;
  font-weight: 700;
  box-shadow: 0 4px 14px rgba(16, 185, 129, 0.25);
}
.btn-danger { background: linear-gradient(135deg, #991b1b 0%, #7f1d1d 100%); border-color: var(--danger); color: #fee2e2; }

.banner {
  padding: 10px 12px;
  border-radius: 10px;
  font-size: 0.88rem;
  font-weight: 600;
  border: 1px solid transparent;
}
.banner-error { background: #450a0a; border-color: var(--danger); color: #fecaca; }
.banner-blocked { background: #451a03; border-color: var(--warn); color: #fde68a; }
.banner-failsafe { background: #450a0a; border-color: var(--danger); color: #fecaca; }

.grid-2 {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 10px;
}

.metric, .sensor-item {
  background: var(--surface-2);
  border: 1px solid var(--border);
  border-radius: 8px;
  padding: 9px 10px;
  display: flex;
  flex-direction: column;
  gap: 2px;
}

.label { font-size: 0.72rem; color: var(--muted); text-transform: uppercase; letter-spacing: 0.04em; }
.value { font-size: 1rem; font-weight: 700; }
.subvalue { font-size: 0.75rem; color: var(--muted); }
.mono { font-variant-numeric: tabular-nums; font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace; }

.sensor-grid {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 8px;
}

.sensor-wide { grid-column: span 2; }
.sensor-val { font-size: 0.9rem; font-weight: 700; }
.sensor-val[data-black="true"] { color: #fcd34d; }
.sensor-val[data-released="true"] { color: #6ee7b7; }
.sensor-val.warn { color: #fca5a5; }

  </style>
</head>
<body>
  <main id="phone-root" data-testid="phone-panel" class="phone-shell">
    <header class="phone-header">
      <div>
        <p class="eyebrow">ESP32 Serving Robot</p>
        <h1>Delivery Control</h1>
      </div>
      <div class="status-cluster">
        <span id="phone-connection" data-testid="connection-status" class="conn-pill" data-conn="connecting">connecting</span>
        <span id="phone-state-badge" data-testid="robot-state" class="state-badge" data-state="idle">idle</span>
      </div>
    </header>

    <div id="phone-error" data-testid="phone-error" role="alert" class="banner banner-error" hidden></div>
    <div id="phone-alert-blocked" data-testid="alert-blocked" role="status" class="banner banner-blocked" hidden></div>
    <div id="phone-alert-failsafe" data-testid="alert-failsafe" role="alert" class="banner banner-failsafe" hidden></div>

    <section class="card" aria-label="Order Dispatch">
      <div class="section-head">
        <h2>New Delivery</h2>
        <span id="phone-selection-summary" data-testid="selection-summary" class="summary-text">Select a table (1, 2, or 3)</span>
      </div>

      <div class="mode-row" role="group" aria-label="Order mode">
        <button id="phone-mode-single" data-testid="mode-single" type="button" class="btn btn-toggle" aria-pressed="true">Single Order</button>
        <button id="phone-mode-two" data-testid="mode-two" type="button" class="btn btn-toggle" aria-pressed="false">Two-Order Trip</button>
      </div>

      <div class="table-row" role="group" aria-label="Target tables">
        <button id="phone-table-1" data-testid="table-1" type="button" class="btn btn-table" data-table="1" aria-pressed="false">Table 1</button>
        <button id="phone-table-2" data-testid="table-2" type="button" class="btn btn-table" data-table="2" aria-pressed="false">Table 2</button>
        <button id="phone-table-3" data-testid="table-3" type="button" class="btn btn-table" data-table="3" aria-pressed="false">Table 3</button>
      </div>

      <div class="action-row">
        <button id="phone-submit-order" data-testid="submit-order" type="button" class="btn btn-primary" disabled>Start Delivery</button>
        <button id="phone-reset-robot" data-testid="reset-robot" type="button" class="btn btn-danger">Reset / Stop</button>
      </div>
    </section>

    <section class="card" aria-label="Trip Telemetry">
      <h2>Trip Telemetry</h2>
      <div class="grid-2">
        <div class="metric">
          <span class="label">Live Trip Time</span>
          <span id="phone-trip-time" data-testid="trip-time" class="value mono" data-ms="0">00:00.0</span>
          <span id="phone-trip-time-ms" data-testid="trip-time-ms" class="subvalue mono">0 ms</span>
        </div>
        <div class="metric">
          <span class="label">Last Completed Trip</span>
          <span id="phone-last-trip-time" data-testid="last-trip-time" class="value mono" data-ms="0">00:00.0</span>
          <span id="phone-last-trip-time-ms" data-testid="last-trip-time-ms" class="subvalue mono">0 ms</span>
        </div>
        <div class="metric">
          <span class="label">Mode</span>
          <span id="phone-active-mode" data-testid="active-mode" class="value">none</span>
        </div>
        <div class="metric">
          <span class="label">Current Target</span>
          <span id="phone-current-target" data-testid="current-target" class="value" data-target="0">—</span>
        </div>
        <div class="metric">
          <span class="label">Targets</span>
          <span id="phone-targets-list" data-testid="targets-list" class="value">—</span>
        </div>
        <div class="metric">
          <span class="label">Pickup Timeout</span>
          <span id="phone-pickup-remaining" data-testid="pickup-remaining" class="value mono" data-ms="0">—</span>
        </div>
        <div class="metric">
          <span class="label">Markers Crossed</span>
          <span id="phone-markers-crossed" data-testid="markers-crossed" class="value mono">0</span>
        </div>
        <div class="metric">
          <span class="label">Return Markers Left</span>
          <span id="phone-return-remaining" data-testid="return-remaining" class="value mono">0</span>
        </div>
      </div>
    </section>

    <section class="card" aria-label="Sensors">
      <h2>Sensors &amp; Alerts</h2>
      <div class="sensor-grid">
        <div class="sensor-item">
          <span class="label">IR Left</span>
          <span id="phone-ir-left" data-testid="sensor-ir-left" class="sensor-val mono" data-black="false">WHITE</span>
        </div>
        <div class="sensor-item">
          <span class="label">IR Right</span>
          <span id="phone-ir-right" data-testid="sensor-ir-right" class="sensor-val mono" data-black="false">WHITE</span>
        </div>
        <div class="sensor-item">
          <span class="label">Ultrasonic</span>
          <span id="phone-distance" data-testid="sensor-distance" class="sensor-val mono" data-cm="120">120.0 cm</span>
        </div>
        <div class="sensor-item">
          <span class="label">Tray Switch</span>
          <span id="phone-tray" data-testid="sensor-tray" class="sensor-val" data-released="false">Loaded (LOW)</span>
        </div>
        <div class="sensor-item sensor-wide">
          <span class="label">Buzzer</span>
          <span id="phone-buzzer" data-testid="sensor-buzzer" class="sensor-val mono">SILENT</span>
        </div>
      </div>
    </section>
  </main>
  <script>
(function () {
  'use strict';

  var POLL_MS = 250;
  var GET_TIMEOUT_MS = 2000;
  var POST_TIMEOUT_MS = 4000;

  var ui = {
    mode: 'single',
    selectedTables: [],
    isSubmitting: false,
    lastStatus: null,
    consecutiveFailures: 0,
    pollTimerId: null,
    pollSeq: 0
  };

  var el = {};

  function $(id) {
    return document.getElementById(id);
  }

  function formatDurationMs(rawMs) {
    var ms = Math.max(0, Math.round(Number(rawMs) || 0));
    var totalSec = Math.floor(ms / 1000);
    var min = Math.floor(totalSec / 60);
    var sec = totalSec % 60;
    var tenths = Math.floor((ms % 1000) / 100);
    return (
      String(min).padStart(2, '0') +
      ':' +
      String(sec).padStart(2, '0') +
      '.' +
      String(tenths)
    );
  }

  function setError(message) {
    if (!el.error) return;
    if (message) {
      el.error.textContent = String(message);
      el.error.hidden = false;
    } else {
      el.error.textContent = '';
      el.error.hidden = true;
    }
  }

  function setConnectionState(conn) {
    if (!el.connection) return;
    el.connection.textContent = conn;
    el.connection.dataset.conn = conn;
  }

  function getTransport() {
    if (window.__PHONE_TRANSPORT__) {
      return window.__PHONE_TRANSPORT__;
    }
    return {
      getStatus: function () {
        return fetchJson('/api/status', { method: 'GET', cache: 'no-store' }, GET_TIMEOUT_MS);
      },
      submitOrder: function (payload) {
        return fetchJson('/api/order', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify(payload)
        }, POST_TIMEOUT_MS);
      },
      resetRobot: function () {
        return fetchJson('/api/reset', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: '{}'
        }, POST_TIMEOUT_MS);
      }
    };
  }

  function fetchJson(url, options, timeoutMs) {
    var controller = typeof AbortController === 'function' ? new AbortController() : null;
    var timer = null;
    var opts = Object.assign({}, options);
    if (controller) {
      opts.signal = controller.signal;
      timer = setTimeout(function () {
        controller.abort();
      }, timeoutMs);
    }
    return fetch(url, opts)
      .then(function (res) {
        return res.text().then(function (txt) {
          var data = null;
          try {
            data = txt ? JSON.parse(txt) : null;
          } catch (_e) {
            data = null;
          }
          return { ok: res.ok, status: res.status, data: data };
        });
      })
      .finally(function () {
        if (timer) clearTimeout(timer);
      });
  }

  function getSortedSelection() {
    return ui.selectedTables.slice().sort(function (a, b) { return a - b; });
  }

  function isSelectionValid() {
    if (ui.mode === 'single') {
      return ui.selectedTables.length === 1;
    }
    return ui.selectedTables.length === 2 && ui.selectedTables[0] !== ui.selectedTables[1];
  }

  function renderControls() {
    var isSingle = ui.mode === 'single';
    el.modeSingle.setAttribute('aria-pressed', isSingle ? 'true' : 'false');
    el.modeTwo.setAttribute('aria-pressed', isSingle ? 'false' : 'true');

    [1, 2, 3].forEach(function (t) {
      var btn = el['table' + t];
      var active = ui.selectedTables.indexOf(t) !== -1;
      btn.setAttribute('aria-pressed', active ? 'true' : 'false');
    });

    if (isSingle) {
      if (ui.selectedTables.length === 1) {
        el.selectionSummary.textContent = 'Selected: Table ' + ui.selectedTables[0] + ' (1-order)';
      } else {
        el.selectionSummary.textContent = 'Select a table (1, 2, or 3)';
      }
    } else {
      if (ui.selectedTables.length === 0) {
        el.selectionSummary.textContent = 'Select 2 distinct tables';
      } else if (ui.selectedTables.length === 1) {
        el.selectionSummary.textContent = 'Selected: Table ' + ui.selectedTables[0] + ' — pick 1 more';
      } else {
        var s = getSortedSelection();
        el.selectionSummary.textContent = 'Selected: Tables ' + s[0] + ' -> ' + s[1] + ' (2-order)';
      }
    }

    var isIdle = Boolean(ui.lastStatus && ui.lastStatus.state === 'idle');
    el.submitOrder.disabled = ui.isSubmitting || !isIdle || !isSelectionValid();
  }

  function applyStatus(status) {
    if (!status || typeof status.state !== 'string') return;
    ui.lastStatus = status;

    var state = status.state;
    el.stateBadge.textContent = state;
    el.stateBadge.dataset.state = state;

    el.activeMode.textContent = status.mode || 'none';

    var targets = Array.isArray(status.targets) ? status.targets : [];
    el.targetsList.textContent = targets.length > 0 ? targets.join(', ') : '—';

    var ct = Number(status.currentTarget || 0);
    if (ct >= 1 && ct <= 3) {
      el.currentTarget.textContent = 'Table ' + ct;
      el.currentTarget.dataset.target = String(ct);
    } else if (state === 'returning' || (state === 'blocked' && status.mode && status.mode !== 'none' && ct === 0)) {
      el.currentTarget.textContent = 'Kitchen (0)';
      el.currentTarget.dataset.target = '0';
    } else {
      el.currentTarget.textContent = '—';
      el.currentTarget.dataset.target = '0';
    }

    el.markersCrossed.textContent = String(Number(status.markersCrossed || 0));
    el.returnRemaining.textContent = String(Number(status.returnMarkersRemaining || 0));

    var tripMs = Math.max(0, Math.round(Number(status.tripTimeMs || 0)));
    el.tripTime.textContent = formatDurationMs(tripMs);
    el.tripTime.dataset.ms = String(tripMs);
    el.tripTimeMs.textContent = tripMs + ' ms';

    var lastTripMs = Math.max(0, Math.round(Number(status.lastTripTimeMs || 0)));
    el.lastTripTime.textContent = formatDurationMs(lastTripMs);
    el.lastTripTime.dataset.ms = String(lastTripMs);
    el.lastTripTimeMs.textContent = lastTripMs + ' ms';

    var timers = status.timers || {};
    var pickupMs = Math.max(0, Math.round(Number(timers.pickupRemainingMs || 0)));
    el.pickupRemaining.dataset.ms = String(pickupMs);
    el.pickupRemaining.textContent = state === 'waiting_for_pickup' ? (pickupMs / 1000).toFixed(1) + ' s' : '—';

    var sensors = status.sensors || {};
    var irL = Boolean(sensors.irLeftBlack);
    var irR = Boolean(sensors.irRightBlack);
    el.irLeft.textContent = irL ? 'BLACK' : 'WHITE';
    el.irLeft.dataset.black = String(irL);
    el.irRight.textContent = irR ? 'BLACK' : 'WHITE';
    el.irRight.dataset.black = String(irR);

    var dist = Number(sensors.distanceCm);
    el.distance.dataset.cm = String(Number.isFinite(dist) ? dist : 0);
    if (!Number.isFinite(dist) || dist <= 0 || dist >= 400) {
      el.distance.textContent = 'Out of range';
      el.distance.classList.remove('warn');
    } else {
      el.distance.textContent = dist.toFixed(1) + ' cm';
      el.distance.classList.toggle('warn', dist < 20);
    }

    var tray = Boolean(sensors.trayReleased);
    el.tray.textContent = tray ? 'Lifted (HIGH)' : 'Loaded (LOW)';
    el.tray.dataset.released = String(tray);

    var beeps = Number(status.blockedBeepCount || 0);
    if (state === 'blocked') {
      el.buzzer.textContent = 'EXCUSE_ME (beeps: ' + beeps + ')';
    } else if (state === 'arrived') {
      el.buzzer.textContent = 'ARRIVED_CHIME';
    } else if (state === 'failsafe') {
      el.buzzer.textContent = 'FAILSAFE_ALERT';
    } else {
      el.buzzer.textContent = 'SILENT';
    }

    if (state === 'blocked') {
      var bSec = (Math.max(0, Number(timers.blockedMs || 0)) / 1000).toFixed(1);
      var dText = Number.isFinite(dist) && dist > 0 && dist < 400 ? dist.toFixed(1) + ' cm' : 'close';
      el.alertBlocked.textContent =
        'Obstacle detected (' + dText + '). Wait: ' + bSec + 's (5.0s beep cycle), beeps: ' + beeps + '.';
      el.alertBlocked.hidden = false;
    } else {
      el.alertBlocked.hidden = true;
      el.alertBlocked.textContent = '';
    }

    if (state === 'failsafe') {
      var reason = status.failsafeReason || 'line_loss_timeout';
      el.alertFailsafe.textContent =
        'FAILSAFE (' + reason + '): Robot stopped. Realign on black tape and press Reset / Stop.';
      el.alertFailsafe.hidden = false;
    } else {
      el.alertFailsafe.hidden = true;
      el.alertFailsafe.textContent = '';
    }

    renderControls();
  }

  function schedulePoll(delayMs) {
    if (ui.pollTimerId !== null) {
      clearTimeout(ui.pollTimerId);
      ui.pollTimerId = null;
    }
    ui.pollSeq += 1;
    ui.pollTimerId = setTimeout(pollOnce, delayMs);
  }

  function pollOnce() {
    if (ui.pollTimerId !== null) {
      clearTimeout(ui.pollTimerId);
      ui.pollTimerId = null;
    }
    var seq = ++ui.pollSeq;
    getTransport()
      .getStatus()
      .then(function (res) {
        if (seq !== ui.pollSeq) return;
        if (res.ok && res.data && typeof res.data.state === 'string') {
          ui.consecutiveFailures = 0;
          setConnectionState('online');
          applyStatus(res.data);
        } else {
          ui.consecutiveFailures += 1;
          if (ui.consecutiveFailures >= 2) setConnectionState('offline');
        }
      })
      .catch(function () {
        if (seq !== ui.pollSeq) return;
        ui.consecutiveFailures += 1;
        if (ui.consecutiveFailures >= 2) setConnectionState('offline');
      })
      .finally(function () {
        if (seq === ui.pollSeq) {
          schedulePoll(POLL_MS);
        }
      });
  }

  function handleModeChange(newMode) {
    ui.mode = newMode;
    if (newMode === 'single' && ui.selectedTables.length > 1) {
      ui.selectedTables = [ui.selectedTables[0]];
    }
    renderControls();
  }

  function handleTableClick(tableNum) {
    if (ui.mode === 'single') {
      ui.selectedTables = [tableNum];
    } else {
      var idx = ui.selectedTables.indexOf(tableNum);
      if (idx !== -1) {
        ui.selectedTables.splice(idx, 1);
      } else if (ui.selectedTables.length < 2) {
        ui.selectedTables.push(tableNum);
      } else {
        ui.selectedTables = [ui.selectedTables[1], tableNum];
      }
    }
    renderControls();
  }

  function handleSubmit() {
    if (ui.isSubmitting || !isSelectionValid()) return;
    ui.isSubmitting = true;
    renderControls();

    var tables = ui.mode === 'two' ? getSortedSelection() : ui.selectedTables.slice();
    var payload = { mode: ui.mode, tables: tables };

    getTransport()
      .submitOrder(payload)
      .then(function (res) {
        if (res.ok && res.data) {
          setError('');
          ui.selectedTables = [];
          ui.consecutiveFailures = 0;
          setConnectionState('online');
          applyStatus(res.data);
          schedulePoll(POLL_MS);
        } else if (res.status === 400) {
          setError((res.data && res.data.error) || 'Invalid order request');
        } else if (res.status === 409) {
          setError((res.data && res.data.error) || 'Robot is busy');
          pollOnce();
        } else {
          setError((res.data && res.data.error) || 'Order request failed');
        }
      })
      .catch(function () {
        setError('Connection lost while submitting order');
      })
      .finally(function () {
        ui.isSubmitting = false;
        renderControls();
      });
  }

  function handleReset() {
    getTransport()
      .resetRobot()
      .then(function (res) {
        if (res.ok && res.data) {
          setError('');
          ui.selectedTables = [];
          ui.consecutiveFailures = 0;
          setConnectionState('online');
          applyStatus(res.data);
          schedulePoll(POLL_MS);
        } else {
          setError((res.data && res.data.error) || 'Failed to reset robot');
        }
      })
      .catch(function () {
        setError('Failed to reset robot');
      });
  }

  function init() {
    el.connection = $('phone-connection');
    el.stateBadge = $('phone-state-badge');
    el.modeSingle = $('phone-mode-single');
    el.modeTwo = $('phone-mode-two');
    el.table1 = $('phone-table-1');
    el.table2 = $('phone-table-2');
    el.table3 = $('phone-table-3');
    el.selectionSummary = $('phone-selection-summary');
    el.submitOrder = $('phone-submit-order');
    el.resetRobot = $('phone-reset-robot');
    el.error = $('phone-error');
    el.alertBlocked = $('phone-alert-blocked');
    el.alertFailsafe = $('phone-alert-failsafe');
    el.activeMode = $('phone-active-mode');
    el.currentTarget = $('phone-current-target');
    el.targetsList = $('phone-targets-list');
    el.markersCrossed = $('phone-markers-crossed');
    el.returnRemaining = $('phone-return-remaining');
    el.tripTime = $('phone-trip-time');
    el.tripTimeMs = $('phone-trip-time-ms');
    el.lastTripTime = $('phone-last-trip-time');
    el.lastTripTimeMs = $('phone-last-trip-time-ms');
    el.pickupRemaining = $('phone-pickup-remaining');
    el.irLeft = $('phone-ir-left');
    el.irRight = $('phone-ir-right');
    el.distance = $('phone-distance');
    el.tray = $('phone-tray');
    el.buzzer = $('phone-buzzer');

    el.modeSingle.addEventListener('click', function () { handleModeChange('single'); });
    el.modeTwo.addEventListener('click', function () { handleModeChange('two'); });
    el.table1.addEventListener('click', function () { handleTableClick(1); });
    el.table2.addEventListener('click', function () { handleTableClick(2); });
    el.table3.addEventListener('click', function () { handleTableClick(3); });
    el.submitOrder.addEventListener('click', handleSubmit);
    el.resetRobot.addEventListener('click', handleReset);

    renderControls();
    pollOnce();
  }

  if (document.readyState === 'loading') {
    document.addEventListener('DOMContentLoaded', init);
  } else {
    init();
  }
})();

  </script>
</body>
</html>
)RAW_HTML_DELIM";
