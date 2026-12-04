(function (root, factory) {
  if (typeof module === 'object' && module.exports) {
    module.exports = factory(require('./robot_fsm.js'));
  } else {
    root.SimEngine = factory(root.RobotFSM);
  }
})(typeof globalThis !== 'undefined' ? globalThis : this, function (RobotFSM) {
  'use strict';

  var TRACK = Object.freeze({
    WIDTH: 900,
    HEIGHT: 360,
    LINE_Y: 195,
    LINE_START_X: 60,
    LINE_END_X: 840,
    TAPE_HALF_WIDTH: 11,
    MARKER_HALF_WIDTH: 13,
    MARKER_HALF_HEIGHT: 36,
    MARKERS: [
      { id: 0, key: 'K', label: 'Kitchen', x: 120 },
      { id: 1, key: 'T1', label: 'Table 1', x: 330 },
      { id: 2, key: 'T2', label: 'Table 2', x: 540 },
      { id: 3, key: 'T3', label: 'Table 3', x: 750 }
    ]
  });

  var ROBOT = Object.freeze({
    WHEELBASE_PX: 41,
    MAX_SPEED_PX_S: 165,
    SENSOR_FORWARD_PX: 24,
    SENSOR_LATERAL_PX: 12,
    FIXED_DT_MS: 20,
    DRIFT_OMEGA_RAD_S: 0.26
  });

  function SimulatorEngine(options) {
    var cfg = options && options.fsmConfig ? options.fsmConfig : undefined;
    this.fsm = new RobotFSM.DeliveryController(cfg);
    this.simTimeMs = 0;
    this.paused = false;
    this.speed = 1;
    this._accumulatorMs = 0;

    this.robot = {
      x: TRACK.MARKERS[0].x,
      y: TRACK.LINE_Y,
      theta: 0,
      leftMotor: 0,
      rightMotor: 0,
      buzzerMode: RobotFSM.BuzzerMode.NONE,
      ledMode: RobotFSM.LedMode.SOLID_IDLE,
      irLeftPos: { x: TRACK.MARKERS[0].x + ROBOT.SENSOR_FORWARD_PX, y: TRACK.LINE_Y - ROBOT.SENSOR_LATERAL_PX },
      irRightPos: { x: TRACK.MARKERS[0].x + ROBOT.SENSOR_FORWARD_PX, y: TRACK.LINE_Y + ROBOT.SENSOR_LATERAL_PX }
    };

    this.manualInputs = {
      distanceCm: 120.0,
      trayReleased: false,
      forceLineLoss: false
    };

    this._trayPulseTimerMs = 0;
    this._events = [];
    this._prevState = this.fsm.state;
    this._prevMarkers = 0;
    this._prevBeepCount = 0;

    this._logEvent('Simulator initialized at Kitchen (0)');
    this._syncSensorSpots();
  }

  SimulatorEngine.prototype._logEvent = function (message) {
    this._events.unshift({
      simTimeMs: Math.round(this.simTimeMs),
      state: this.fsm.state,
      message: message
    });
    if (this._events.length > 40) {
      this._events.length = 40;
    }
  };

  SimulatorEngine.prototype.getEvents = function () {
    return this._events.slice();
  };

  SimulatorEngine.prototype.setPaused = function (paused) {
    this.paused = Boolean(paused);
  };

  SimulatorEngine.prototype.setSpeed = function (speed) {
    var s = Number(speed);
    if (Number.isFinite(s) && s > 0) {
      this.speed = s;
    }
  };

  SimulatorEngine.prototype.setDistanceCm = function (cm) {
    var v = Number(cm);
    if (Number.isFinite(v)) {
      this.manualInputs.distanceCm = Math.max(2, Math.min(400, v));
    }
  };

  SimulatorEngine.prototype.setObstacleInjected = function (enabled) {
    this.manualInputs.distanceCm = enabled ? 12.0 : 120.0;
  };

  SimulatorEngine.prototype.setLineLossForced = function (enabled) {
    this.manualInputs.forceLineLoss = Boolean(enabled);
  };

  SimulatorEngine.prototype.setTrayReleased = function (released) {
    this.manualInputs.trayReleased = Boolean(released);
    this._trayPulseTimerMs = 0;
  };

  SimulatorEngine.prototype.pulseTrayLift = function (durationMs) {
    this.manualInputs.trayReleased = true;
    this._trayPulseTimerMs = Number.isFinite(durationMs) && durationMs > 0 ? durationMs : 600;
  };

  SimulatorEngine.prototype._syncSensorSpots = function () {
    var cosT = Math.cos(this.robot.theta);
    var sinT = Math.sin(this.robot.theta);
    var df = ROBOT.SENSOR_FORWARD_PX;
    var dl = ROBOT.SENSOR_LATERAL_PX;

    this.robot.irLeftPos = {
      x: this.robot.x + df * cosT + dl * sinT,
      y: this.robot.y + df * sinT - dl * cosT
    };
    this.robot.irRightPos = {
      x: this.robot.x + df * cosT - dl * sinT,
      y: this.robot.y + df * sinT + dl * cosT
    };
  };

  SimulatorEngine.prototype._sampleIrBlack = function (px, py) {
    if (this.manualInputs.forceLineLoss) {
      return false;
    }
    var onTape =
      px >= TRACK.LINE_START_X &&
      px <= TRACK.LINE_END_X &&
      Math.abs(py - TRACK.LINE_Y) <= TRACK.TAPE_HALF_WIDTH;
    if (onTape) return true;

    for (var i = 0; i < TRACK.MARKERS.length; i++) {
      var m = TRACK.MARKERS[i];
      if (
        Math.abs(px - m.x) <= TRACK.MARKER_HALF_WIDTH &&
        Math.abs(py - TRACK.LINE_Y) <= TRACK.MARKER_HALF_HEIGHT
      ) {
        return true;
      }
    }
    return false;
  };

  SimulatorEngine.prototype._stepFixed = function (dtMs) {
    this.simTimeMs += dtMs;

    if (this._trayPulseTimerMs > 0) {
      this._trayPulseTimerMs = Math.max(0, this._trayPulseTimerMs - dtMs);
      if (this._trayPulseTimerMs === 0) {
        this.manualInputs.trayReleased = false;
      }
    }

    this._syncSensorSpots();

    var irLeftBlack = this._sampleIrBlack(this.robot.irLeftPos.x, this.robot.irLeftPos.y);
    var irRightBlack = this._sampleIrBlack(this.robot.irRightPos.x, this.robot.irRightPos.y);

    var out = this.fsm.tick({
      nowMs: this.simTimeMs,
      irLeftBlack: irLeftBlack,
      irRightBlack: irRightBlack,
      distanceCm: this.manualInputs.distanceCm,
      trayReleased: this.manualInputs.trayReleased
    });

    this.robot.leftMotor = out.leftMotor;
    this.robot.rightMotor = out.rightMotor;
    this.robot.buzzerMode = out.buzzerMode;
    this.robot.ledMode = out.ledMode;

    var dtSec = dtMs / 1000.0;
    var vL = (out.leftMotor / 255.0) * ROBOT.MAX_SPEED_PX_S;
    var vR = (out.rightMotor / 255.0) * ROBOT.MAX_SPEED_PX_S;
    var v = (vL + vR) * 0.5;
    var omega = (vL - vR) / ROBOT.WHEELBASE_PX;

    if (Math.abs(v) > 1 && Math.abs(vL - vR) < 1) {
      omega += ROBOT.DRIFT_OMEGA_RAD_S;
    }

    this.robot.theta += omega * dtSec;
    this.robot.x += v * Math.cos(this.robot.theta) * dtSec;
    this.robot.y += v * Math.sin(this.robot.theta) * dtSec;

    this.robot.x = Math.max(30, Math.min(TRACK.WIDTH - 30, this.robot.x));
    this.robot.y = Math.max(40, Math.min(TRACK.HEIGHT - 40, this.robot.y));
    this._syncSensorSpots();

    if (this.fsm.state !== this._prevState) {
      this._logEvent('State: ' + this._prevState + ' -> ' + this.fsm.state);
      this._prevState = this.fsm.state;
      if (this.fsm.state === RobotFSM.State.IDLE) {
        this.robot.x = TRACK.MARKERS[0].x;
        this.robot.y = TRACK.LINE_Y;
        this.robot.theta = 0;
        this._syncSensorSpots();
        this._logEvent('Trip completed at Kitchen (' + this.fsm.lastTripTimeMs + ' ms)');
      }
    }

    if (this.fsm.markersCrossed !== this._prevMarkers) {
      this._prevMarkers = this.fsm.markersCrossed;
      if (this.fsm.markersCrossed > 0) {
        this._logEvent('Marker crossed: Table ' + this.fsm.markersCrossed);
      }
    }

    if (this.fsm.blockedBeepCount !== this._prevBeepCount) {
      this._prevBeepCount = this.fsm.blockedBeepCount;
      if (this.fsm.blockedBeepCount > 0) {
        this._logEvent('EXCUSE_ME beep #' + this.fsm.blockedBeepCount);
      }
    }
  };

  SimulatorEngine.prototype.stepRealMs = function (realDtMs) {
    if (this.paused) return;
    var clampedReal = Math.max(0, Math.min(100, Number(realDtMs) || 0));
    this._accumulatorMs += clampedReal * this.speed;
    var safety = 0;
    while (this._accumulatorMs >= ROBOT.FIXED_DT_MS && safety < 200) {
      this._stepFixed(ROBOT.FIXED_DT_MS);
      this._accumulatorMs -= ROBOT.FIXED_DT_MS;
      safety += 1;
    }
  };

  SimulatorEngine.prototype.stepSimMs = function (simMs) {
    var remaining = Math.max(0, Number(simMs) || 0);
    while (remaining >= ROBOT.FIXED_DT_MS) {
      this._stepFixed(ROBOT.FIXED_DT_MS);
      remaining -= ROBOT.FIXED_DT_MS;
    }
    if (remaining > 0) {
      this._stepFixed(remaining);
    }
  };

  SimulatorEngine.prototype.getStatus = function () {
    return this.fsm.getStatus();
  };

  SimulatorEngine.prototype.postOrder = function (body) {
    if (this.fsm.state !== RobotFSM.State.IDLE) {
      return { ok: false, status: 409, data: { error: 'Robot is busy' } };
    }
    if (!body || typeof body !== 'object') {
      return { ok: false, status: 400, data: { error: 'Invalid JSON body' } };
    }
    var mode = body.mode;
    var tables = body.tables;
    if (!Array.isArray(tables)) {
      return { ok: false, status: 400, data: { error: 'tables must be an array' } };
    }

    if (mode === 'single') {
      if (tables.length !== 1 || !this.fsm.startSingleOrder(Number(tables[0]), this.simTimeMs)) {
        return { ok: false, status: 400, data: { error: 'Single order requires 1 table in {1, 2, 3}' } };
      }
      this._prevState = this.fsm.state;
      this._prevMarkers = 0;
      this._prevBeepCount = 0;
      this._logEvent('Order started: single Table ' + this.fsm.targets[0]);
      return { ok: true, status: 200, data: this.fsm.getStatus() };
    }

    if (mode === 'two') {
      if (
        tables.length !== 2 ||
        !this.fsm.startTwoOrder(Number(tables[0]), Number(tables[1]), this.simTimeMs)
      ) {
        return { ok: false, status: 400, data: { error: 'Two-order requires 2 distinct tables in {1, 2, 3}' } };
      }
      this._prevState = this.fsm.state;
      this._prevMarkers = 0;
      this._prevBeepCount = 0;
      this._logEvent('Order started: two-order Tables ' + this.fsm.targets.join(' -> '));
      return { ok: true, status: 200, data: this.fsm.getStatus() };
    }

    return { ok: false, status: 400, data: { error: 'mode must be single or two' } };
  };

  SimulatorEngine.prototype.postReset = function () {
    var out = this.fsm.reset(this.simTimeMs);
    this.robot.x = TRACK.MARKERS[0].x;
    this.robot.y = TRACK.LINE_Y;
    this.robot.theta = 0;
    this.robot.leftMotor = out.leftMotor;
    this.robot.rightMotor = out.rightMotor;
    this.robot.buzzerMode = out.buzzerMode;
    this.robot.ledMode = out.ledMode;
    this.manualInputs.forceLineLoss = false;
    this.manualInputs.distanceCm = 120.0;
    this.manualInputs.trayReleased = false;
    this._trayPulseTimerMs = 0;
    this._prevState = this.fsm.state;
    this._prevMarkers = 0;
    this._prevBeepCount = 0;
    this._syncSensorSpots();
    this._logEvent('Reset to Kitchen (idle)');
    return { ok: true, status: 200, data: this.fsm.getStatus() };
  };

  return {
    TRACK: TRACK,
    ROBOT: ROBOT,
    SimulatorEngine: SimulatorEngine
  };
});
