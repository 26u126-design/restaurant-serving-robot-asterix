(function () {
  'use strict';

  function SoundController() {
    this.enabled = true;
    this.ctx = null;
  }

  SoundController.prototype._ensureCtx = function () {
    if (!this.enabled) return null;
    if (this.ctx) return this.ctx;
    var AudioCtx = window.AudioContext || window.webkitAudioContext;
    if (!AudioCtx) return null;
    try {
      this.ctx = new AudioCtx();
      return this.ctx;
    } catch (_e) {
      return null;
    }
  };

  SoundController.prototype.playTone = function (freq, durationSec) {
    var ctx = this._ensureCtx();
    if (!ctx) return;
    try {
      if (ctx.state === 'suspended' && typeof ctx.resume === 'function') {
        ctx.resume().catch(function () {});
      }
      var osc = ctx.createOscillator();
      var gain = ctx.createGain();
      osc.type = 'square';
      osc.frequency.value = freq;
      gain.gain.setValueAtTime(0.05, ctx.currentTime);
      gain.gain.exponentialRampToValueAtTime(0.001, ctx.currentTime + durationSec);
      osc.connect(gain);
      gain.connect(ctx.destination);
      osc.start();
      osc.stop(ctx.currentTime + durationSec);
    } catch (_e) {
      // Headless / autoplay restricted environments safely ignore audio playback
    }
  };

  SoundController.prototype.playPattern = function (mode) {
    if (!this.enabled || mode === 'NONE') return;
    if (mode === 'EXCUSE_ME') {
      this.playTone(880, 0.14);
    } else if (mode === 'ARRIVED_CHIME') {
      this.playTone(660, 0.15);
    } else if (mode === 'COMPLETE_CHIME') {
      this.playTone(988, 0.18);
    } else if (mode === 'FAILSAFE_ALERT') {
      this.playTone(320, 0.25);
    }
  };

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

  function init() {
    var engine = new window.SimEngine.SimulatorEngine();
    var renderer = new window.SimRenderer.TrackRenderer($('sim-canvas'));
    var sound = new SoundController();
    window.__SIM_ENGINE__ = engine;

    var ui = {
      mode: 'single',
      selectedTables: [],
      lastBeepCount: 0,
      lastState: engine.fsm.state,
      lastEventSig: ''
    };

    var el = {
      playPause: $('sim-play-pause'),
      speed: $('sim-speed'),
      audioToggle: $('sim-audio-toggle'),
      distanceSlider: $('sim-distance-slider'),
      distanceValue: $('sim-distance-value'),
      obstacleInject: $('sim-obstacle-inject'),
      lineLoss: $('sim-line-loss'),
      trayToggle: $('sim-tray-toggle'),
      trayPulse: $('sim-tray-pulse'),
      fsmStates: $('sim-fsm-states'),
      motors: $('sim-motors'),
      eventLog: $('sim-event-log'),

      connection: $('phone-connection'),
      stateBadge: $('phone-state-badge'),
      modeSingle: $('phone-mode-single'),
      modeTwo: $('phone-mode-two'),
      table1: $('phone-table-1'),
      table2: $('phone-table-2'),
      table3: $('phone-table-3'),
      selectionSummary: $('phone-selection-summary'),
      submitOrder: $('phone-submit-order'),
      resetRobot: $('phone-reset-robot'),
      error: $('phone-error'),
      alertBlocked: $('phone-alert-blocked'),
      alertFailsafe: $('phone-alert-failsafe'),
      activeMode: $('phone-active-mode'),
      currentTarget: $('phone-current-target'),
      targetsList: $('phone-targets-list'),
      markersCrossed: $('phone-markers-crossed'),
      returnRemaining: $('phone-return-remaining'),
      tripTime: $('phone-trip-time'),
      tripTimeMs: $('phone-trip-time-ms'),
      lastTripTime: $('phone-last-trip-time'),
      lastTripTimeMs: $('phone-last-trip-time-ms'),
      pickupRemaining: $('phone-pickup-remaining'),
      irLeft: $('phone-ir-left'),
      irRight: $('phone-ir-right'),
      distance: $('phone-distance'),
      tray: $('phone-tray'),
      buzzer: $('phone-buzzer')
    };

    function setError(message) {
      if (message) {
        el.error.textContent = String(message);
        el.error.hidden = false;
      } else {
        el.error.textContent = '';
        el.error.hidden = true;
      }
    }

    function getSortedSelection() {
      return ui.selectedTables.slice().sort(function (a, b) { return a - b; });
    }

    function isSelectionValid() {
      if (ui.mode === 'single') return ui.selectedTables.length === 1;
      return ui.selectedTables.length === 2 && ui.selectedTables[0] !== ui.selectedTables[1];
    }

    function renderPhoneControls(status) {
      var isSingle = ui.mode === 'single';
      el.modeSingle.setAttribute('aria-pressed', isSingle ? 'true' : 'false');
      el.modeTwo.setAttribute('aria-pressed', isSingle ? 'false' : 'true');

      [1, 2, 3].forEach(function (t) {
        var active = ui.selectedTables.indexOf(t) !== -1;
        el['table' + t].setAttribute('aria-pressed', active ? 'true' : 'false');
      });

      if (isSingle) {
        el.selectionSummary.textContent =
          ui.selectedTables.length === 1
            ? 'Selected: Table ' + ui.selectedTables[0] + ' (1-order)'
            : 'Select a table (1, 2, or 3)';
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

      el.submitOrder.disabled = status.state !== 'idle' || !isSelectionValid();
    }

    function renderTelemetry(status) {
      var state = status.state;
      el.connection.textContent = 'online';
      el.connection.dataset.conn = 'online';

      el.stateBadge.textContent = state;
      el.stateBadge.dataset.state = state;
      el.activeMode.textContent = status.mode;
      el.targetsList.textContent = status.targets.length > 0 ? status.targets.join(', ') : '—';

      if (status.currentTarget >= 1 && status.currentTarget <= 3) {
        el.currentTarget.textContent = 'Table ' + status.currentTarget;
        el.currentTarget.dataset.target = String(status.currentTarget);
      } else if (state === 'returning' || (state === 'blocked' && status.mode !== 'none' && status.currentTarget === 0)) {
        el.currentTarget.textContent = 'Kitchen (0)';
        el.currentTarget.dataset.target = '0';
      } else {
        el.currentTarget.textContent = '—';
        el.currentTarget.dataset.target = '0';
      }

      el.markersCrossed.textContent = String(status.markersCrossed);
      el.returnRemaining.textContent = String(status.returnMarkersRemaining);

      el.tripTime.textContent = formatDurationMs(status.tripTimeMs);
      el.tripTime.dataset.ms = String(status.tripTimeMs);
      el.tripTimeMs.textContent = status.tripTimeMs + ' ms';

      el.lastTripTime.textContent = formatDurationMs(status.lastTripTimeMs);
      el.lastTripTime.dataset.ms = String(status.lastTripTimeMs);
      el.lastTripTimeMs.textContent = status.lastTripTimeMs + ' ms';

      var pickupMs = status.timers.pickupRemainingMs;
      el.pickupRemaining.dataset.ms = String(pickupMs);
      el.pickupRemaining.textContent = state === 'waiting_for_pickup' ? (pickupMs / 1000).toFixed(1) + ' s' : '—';

      el.irLeft.textContent = status.sensors.irLeftBlack ? 'BLACK' : 'WHITE';
      el.irLeft.dataset.black = String(status.sensors.irLeftBlack);
      el.irRight.textContent = status.sensors.irRightBlack ? 'BLACK' : 'WHITE';
      el.irRight.dataset.black = String(status.sensors.irRightBlack);

      var dist = status.sensors.distanceCm;
      el.distance.dataset.cm = String(dist);
      if (dist <= 0 || dist >= 400) {
        el.distance.textContent = 'Out of range';
        el.distance.classList.remove('warn');
      } else {
        el.distance.textContent = dist.toFixed(1) + ' cm';
        el.distance.classList.toggle('warn', dist < 20);
      }

      el.tray.textContent = status.sensors.trayReleased ? 'Lifted (HIGH)' : 'Loaded (LOW)';
      el.tray.dataset.released = String(status.sensors.trayReleased);

      if (state === 'blocked') {
        el.buzzer.textContent = 'EXCUSE_ME (beeps: ' + status.blockedBeepCount + ')';
        el.alertBlocked.textContent =
          'Obstacle detected (' +
          dist.toFixed(1) +
          ' cm). Wait: ' +
          (status.timers.blockedMs / 1000).toFixed(1) +
          's (5.0s beep cycle), beeps: ' +
          status.blockedBeepCount +
          '.';
        el.alertBlocked.hidden = false;
      } else {
        el.alertBlocked.hidden = true;
        el.alertBlocked.textContent = '';
        if (state === 'arrived') {
          el.buzzer.textContent = 'ARRIVED_CHIME';
        } else if (state === 'failsafe') {
          el.buzzer.textContent = 'FAILSAFE_ALERT';
        } else {
          el.buzzer.textContent = 'SILENT';
        }
      }

      if (state === 'failsafe') {
        el.alertFailsafe.textContent =
          'FAILSAFE (' + (status.failsafeReason || 'line_loss_timeout') + '): Robot stopped. Press Reset / Stop.';
        el.alertFailsafe.hidden = false;
      } else {
        el.alertFailsafe.hidden = true;
        el.alertFailsafe.textContent = '';
      }

      // Simulator-specific widgets
      var pills = el.fsmStates.querySelectorAll('.fsm-pill');
      for (var i = 0; i < pills.length; i++) {
        var pill = pills[i];
        pill.dataset.active = pill.textContent === state ? 'true' : 'false';
      }

      el.motors.textContent = 'L: ' + engine.robot.leftMotor + ', R: ' + engine.robot.rightMotor;
      el.distanceSlider.value = String(Math.round(engine.manualInputs.distanceCm));
      el.distanceValue.textContent = Math.round(engine.manualInputs.distanceCm) + ' cm';

      var obstacleActive = engine.manualInputs.distanceCm < 20;
      el.obstacleInject.setAttribute('aria-pressed', obstacleActive ? 'true' : 'false');
      el.obstacleInject.textContent = obstacleActive ? 'Clear Obstacle (>= 20 cm)' : 'Inject Obstacle (< 20 cm)';

      el.lineLoss.setAttribute('aria-pressed', engine.manualInputs.forceLineLoss ? 'true' : 'false');
      el.trayToggle.setAttribute('aria-pressed', engine.manualInputs.trayReleased ? 'true' : 'false');
      el.trayToggle.textContent = engine.manualInputs.trayReleased ? 'Tray: Lifted (HIGH)' : 'Tray: Loaded (LOW)';

      var events = engine.getEvents();
      var sig = events.length > 0 ? events[0].simTimeMs + ':' + events[0].message + ':' + events.length : '';
      if (sig !== ui.lastEventSig) {
        ui.lastEventSig = sig;
        el.eventLog.textContent = '';
        var limit = Math.min(20, events.length);
        for (var j = 0; j < limit; j++) {
          var li = document.createElement('li');
          li.textContent = '[' + (events[j].simTimeMs / 1000).toFixed(2) + 's] ' + events[j].message;
          el.eventLog.appendChild(li);
        }
      }

      renderPhoneControls(status);
    }

    function checkAudioTransitions(status) {
      if (status.state !== ui.lastState) {
        if (status.state === 'arrived') sound.playPattern('ARRIVED_CHIME');
        else if (status.state === 'failsafe') sound.playPattern('FAILSAFE_ALERT');
        else if (status.state === 'idle' && ui.lastState === 'returning') sound.playPattern('COMPLETE_CHIME');
        ui.lastState = status.state;
      }
      if (status.blockedBeepCount > ui.lastBeepCount) {
        ui.lastBeepCount = status.blockedBeepCount;
        sound.playPattern('EXCUSE_ME');
      } else if (status.blockedBeepCount === 0) {
        ui.lastBeepCount = 0;
      }
    }

    // Event bindings — Simulator controls
    el.playPause.addEventListener('click', function () {
      engine.setPaused(!engine.paused);
      el.playPause.setAttribute('aria-pressed', engine.paused ? 'true' : 'false');
      el.playPause.textContent = engine.paused ? 'Resume' : 'Pause';
    });

    el.speed.addEventListener('change', function () {
      engine.setSpeed(el.speed.value);
    });

    el.audioToggle.addEventListener('click', function () {
      sound.enabled = !sound.enabled;
      el.audioToggle.setAttribute('aria-pressed', sound.enabled ? 'true' : 'false');
      el.audioToggle.textContent = sound.enabled ? 'Audio: On' : 'Audio: Muted';
    });

    el.distanceSlider.addEventListener('input', function () {
      engine.setDistanceCm(Number(el.distanceSlider.value));
      renderTelemetry(engine.getStatus());
    });

    el.obstacleInject.addEventListener('click', function () {
      engine.setObstacleInjected(!(engine.manualInputs.distanceCm < 20));
      renderTelemetry(engine.getStatus());
    });

    el.lineLoss.addEventListener('click', function () {
      engine.setLineLossForced(!engine.manualInputs.forceLineLoss);
      renderTelemetry(engine.getStatus());
    });

    el.trayToggle.addEventListener('click', function () {
      engine.setTrayReleased(!engine.manualInputs.trayReleased);
      renderTelemetry(engine.getStatus());
    });

    el.trayPulse.addEventListener('click', function () {
      engine.pulseTrayLift(600);
      renderTelemetry(engine.getStatus());
    });

    // Event bindings — Phone Control View
    el.modeSingle.addEventListener('click', function () {
      ui.mode = 'single';
      if (ui.selectedTables.length > 1) ui.selectedTables = [ui.selectedTables[0]];
      renderPhoneControls(engine.getStatus());
    });

    el.modeTwo.addEventListener('click', function () {
      ui.mode = 'two';
      renderPhoneControls(engine.getStatus());
    });

    [1, 2, 3].forEach(function (t) {
      el['table' + t].addEventListener('click', function () {
        if (ui.mode === 'single') {
          ui.selectedTables = [t];
        } else {
          var idx = ui.selectedTables.indexOf(t);
          if (idx !== -1) ui.selectedTables.splice(idx, 1);
          else if (ui.selectedTables.length < 2) ui.selectedTables.push(t);
          else ui.selectedTables = [ui.selectedTables[1], t];
        }
        renderPhoneControls(engine.getStatus());
      });
    });

    el.submitOrder.addEventListener('click', function () {
      if (!isSelectionValid()) return;
      var tables = ui.mode === 'two' ? getSortedSelection() : ui.selectedTables.slice();
      var res = engine.postOrder({ mode: ui.mode, tables: tables });
      if (res.ok) {
        setError('');
        ui.selectedTables = [];
        renderTelemetry(res.data);
      } else {
        setError((res.data && res.data.error) || 'Invalid order request');
      }
    });

    el.resetRobot.addEventListener('click', function () {
      var res = engine.postReset();
      setError('');
      ui.selectedTables = [];
      ui.lastBeepCount = 0;
      ui.lastState = 'idle';
      renderTelemetry(res.data);
    });

    var lastFrameTs = null;
    function frame(ts) {
      if (lastFrameTs === null) lastFrameTs = ts;
      var realDt = ts - lastFrameTs;
      lastFrameTs = ts;

      engine.stepRealMs(realDt);
      var status = engine.getStatus();
      checkAudioTransitions(status);
      renderer.render(engine);
      renderTelemetry(status);

      window.requestAnimationFrame(frame);
    }

    renderTelemetry(engine.getStatus());
    renderer.render(engine);
    window.requestAnimationFrame(frame);
  }

  if (document.readyState === 'loading') {
    document.addEventListener('DOMContentLoaded', init);
  } else {
    init();
  }
})();
