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
