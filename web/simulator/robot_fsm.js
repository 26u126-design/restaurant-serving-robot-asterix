(function (root, factory) {
  if (typeof module === 'object' && module.exports) {
    module.exports = factory();
  } else {
    root.RobotFSM = factory();
  }
})(typeof globalThis !== 'undefined' ? globalThis : this, function () {
  'use strict';

  var State = Object.freeze({
    IDLE: 'idle',
    DELIVERING: 'delivering',
    ARRIVED: 'arrived',
    WAITING_FOR_PICKUP: 'waiting_for_pickup',
    RETURNING: 'returning',
    BLOCKED: 'blocked',
    FAILSAFE: 'failsafe'
  });

  var OrderMode = Object.freeze({
    NONE: 'none',
    SINGLE: 'single',
    TWO: 'two'
  });

  var BuzzerMode = Object.freeze({
    NONE: 'NONE',
    EXCUSE_ME: 'EXCUSE_ME',
    ARRIVED_CHIME: 'ARRIVED_CHIME',
    COMPLETE_CHIME: 'COMPLETE_CHIME',
    FAILSAFE_ALERT: 'FAILSAFE_ALERT'
  });

  var LedMode = Object.freeze({
    SOLID_IDLE: 'SOLID_IDLE',
    SLOW_BLINK_ACTIVE: 'SLOW_BLINK_ACTIVE',
    DOUBLE_BLINK_WAIT: 'DOUBLE_BLINK_WAIT',
    FAST_BLINK_ALERT: 'FAST_BLINK_ALERT'
  });

  var DEFAULT_CONFIG = Object.freeze({
    MARKER_DEBOUNCE_MS: 500,
    OBSTACLE_THRESHOLD_CM: 20.0,
    BLOCKED_WAIT_MS: 5000,
    PICKUP_TIMEOUT_MS: 20000,
    LINE_LOSS_FAILSAFE_MS: 1000,
    ARRIVED_DWELL_MS: 500,
    TURN_MIN_MS: 600,
    TURN_TIMEOUT_MS: 4500,
    BASE_SPEED: 165,
    TURN_CORRECTION_FAST: 210,
    TURN_CORRECTION_SLOW: 25,
    SPIN_SPEED: 145
  });

  function isValidTable(t) {
    return Number.isInteger(t) && t >= 1 && t <= 3;
  }

  function isObstacleClose(distanceCm, thresholdCm) {
    return Number.isFinite(distanceCm) && distanceCm > 0 && distanceCm < thresholdCm;
  }

  function DeliveryController(config) {
    this.config = Object.assign({}, DEFAULT_CONFIG, config || {});
    this.lastTripTimeMs = 0;
    this._resetInternal(0);
  }

  DeliveryController.prototype._resetInternal = function (nowMs) {
    this.state = State.IDLE;
    this.mode = OrderMode.NONE;
    this.targets = [];
    this.currentTargetIndex = 0;
    this.currentTarget = 0;
    this.markersCrossed = 0;
    this.returnMarkersRemaining = 0;
    this.tripTimeMs = 0;
    this.blockedBeepCount = 0;
    this.failsafeReason = '';

    this.blockedMs = 0;
    this.pickupRemainingMs = 0;
    this.lineLossMs = 0;

    this.lastSensors = {
      irLeftBlack: false,
      irRightBlack: false,
      distanceCm: 120.0,
      trayReleased: false
    };

    this._tripStartMs = nowMs || 0;
    this._stateEnterMs = nowMs || 0;
    this._prevTickMs = nowMs || 0;
    this._markerCooldownMs = 0;
    this._prevBothBlack = false;
    this._departingMarkerGuard = false;
    this._lineLossStartMs = null;

    this._resumeState = null;
    this._blockedStartMs = 0;
    this._lastBeepStep = 0;
    this._beepActiveUntilMs = 0;

    this._turningAround = false;
    this._turnElapsedMs = 0;
  };

  DeliveryController.prototype.reset = function (nowMs) {
    var t = Number.isFinite(nowMs) ? nowMs : this._prevTickMs;
    this._resetInternal(t);
    return {
      leftMotor: 0,
      rightMotor: 0,
      buzzerMode: BuzzerMode.NONE,
      ledMode: LedMode.SOLID_IDLE
    };
  };

  DeliveryController.prototype.startSingleOrder = function (table, nowMs) {
    if (this.state !== State.IDLE || !isValidTable(table)) {
      return false;
    }
    var t = Number.isFinite(nowMs) ? nowMs : 0;
    this._beginTrip(OrderMode.SINGLE, [table], t);
    return true;
  };

  DeliveryController.prototype.startTwoOrder = function (tableA, tableB, nowMs) {
    if (this.state !== State.IDLE || !isValidTable(tableA) || !isValidTable(tableB) || tableA === tableB) {
      return false;
    }
    var t = Number.isFinite(nowMs) ? nowMs : 0;
    var sorted = tableA < tableB ? [tableA, tableB] : [tableB, tableA];
    this._beginTrip(OrderMode.TWO, sorted, t);
    return true;
  };

  DeliveryController.prototype._beginTrip = function (mode, targets, nowMs) {
    this.state = State.DELIVERING;
    this.mode = mode;
    this.targets = targets.slice();
    this.currentTargetIndex = 0;
    this.currentTarget = this.targets[0];
    this.markersCrossed = 0;
    this.returnMarkersRemaining = 0;
    this.tripTimeMs = 0;
    this.blockedBeepCount = 0;
    this.failsafeReason = '';
    this.blockedMs = 0;
    this.pickupRemainingMs = 0;
    this.lineLossMs = 0;

    this._tripStartMs = nowMs;
    this._stateEnterMs = nowMs;
    this._prevTickMs = nowMs;
    this._markerCooldownMs = 0;
    this._markerHoldMs = 0;
    this._markerCountedThisBand = false;
    this._prevBothBlack = true;
    this._departingMarkerGuard = true;
    this._lineLossStartMs = null;
    this._resumeState = null;
    this._turningAround = false;
    this._turnElapsedMs = 0;
  };

  DeliveryController.prototype._computeLineSteering = function (irLeftBlack, irRightBlack) {
    var cfg = this.config;
    if (irLeftBlack && !irRightBlack) {
      return { leftMotor: cfg.TURN_CORRECTION_SLOW, rightMotor: cfg.TURN_CORRECTION_FAST };
    }
    if (!irLeftBlack && irRightBlack) {
      return { leftMotor: cfg.TURN_CORRECTION_FAST, rightMotor: cfg.TURN_CORRECTION_SLOW };
    }
    return { leftMotor: cfg.BASE_SPEED, rightMotor: cfg.BASE_SPEED };
  };

  DeliveryController.prototype._checkLineLoss = function (irLeftBlack, irRightBlack, nowMs) {
    if (!irLeftBlack && !irRightBlack) {
      if (this._lineLossStartMs === null) {
        this._lineLossStartMs = nowMs;
      }
      this.lineLossMs = Math.max(0, nowMs - this._lineLossStartMs);
      if (this.lineLossMs > this.config.LINE_LOSS_FAILSAFE_MS) {
        this.state = State.FAILSAFE;
        this.failsafeReason = 'line_loss_timeout';
        return true;
      }
    } else {
      this._lineLossStartMs = null;
      this.lineLossMs = 0;
    }
    return false;
  };

  DeliveryController.prototype._detectMarkerRisingEdge = function (bothBlack, activeDt) {
    this._markerCooldownMs = Math.max(0, this._markerCooldownMs - activeDt);
    if (this._departingMarkerGuard) {
      if (!bothBlack) {
        this._departingMarkerGuard = false;
      }
      this._prevBothBlack = bothBlack;
      return false;
    }
    var rising = bothBlack && !this._prevBothBlack;
    this._prevBothBlack = bothBlack;
    if (rising && this._markerCooldownMs === 0) {
      this._markerCooldownMs = this.config.MARKER_DEBOUNCE_MS;
      return true;
    }
    return false;
  };

  DeliveryController.prototype._enterBlocked = function (nowMs) {
    this._resumeState = this.state;
    this.state = State.BLOCKED;
    this._blockedStartMs = nowMs;
    this.blockedMs = 0;
    this._lastBeepStep = 0;
    this._beepActiveUntilMs = 0;
    this._lineLossStartMs = null;
    this.lineLossMs = 0;
  };

  DeliveryController.prototype.tick = function (inputs) {
    var cfg = this.config;
    var nowMs = Number(inputs && inputs.nowMs) || 0;
    var dt = Math.max(0, nowMs - this._prevTickMs);
    var activeDt = dt;
    this._prevTickMs = nowMs;

    var irLeftBlack = Boolean(inputs && inputs.irLeftBlack);
    var irRightBlack = Boolean(inputs && inputs.irRightBlack);
    var distanceCm = Number(inputs && inputs.distanceCm);
    if (!Number.isFinite(distanceCm)) distanceCm = 400.0;
    var trayReleased = Boolean(inputs && inputs.trayReleased);

    this.lastSensors = {
      irLeftBlack: irLeftBlack,
      irRightBlack: irRightBlack,
      distanceCm: distanceCm,
      trayReleased: trayReleased
    };

    var bothBlack = irLeftBlack && irRightBlack;
    var obstacle = isObstacleClose(distanceCm, cfg.OBSTACLE_THRESHOLD_CM);

    if (this.state === State.IDLE) {
      return {
        leftMotor: 0,
        rightMotor: 0,
        buzzerMode: BuzzerMode.NONE,
        ledMode: LedMode.SOLID_IDLE
      };
    }

    if (this.state === State.FAILSAFE) {
      return {
        leftMotor: 0,
        rightMotor: 0,
        buzzerMode: BuzzerMode.FAILSAFE_ALERT,
        ledMode: LedMode.FAST_BLINK_ALERT
      };
    }

    this.tripTimeMs = Math.max(0, nowMs - this._tripStartMs);

    if (this.state === State.BLOCKED) {
      if (!obstacle) {
        this.state = this._resumeState || State.DELIVERING;
        this._resumeState = null;
        this.blockedMs = 0;
        this._lineLossStartMs = null;
        this.lineLossMs = 0;
        activeDt = 0;
      } else {
        this.blockedMs = Math.max(0, nowMs - this._blockedStartMs);
        var step = Math.floor(this.blockedMs / cfg.BLOCKED_WAIT_MS);
        if (step > this._lastBeepStep) {
          this._lastBeepStep = step;
          this.blockedBeepCount += 1;
          this._beepActiveUntilMs = nowMs + 600;
        }
        return {
          leftMotor: 0,
          rightMotor: 0,
          buzzerMode: nowMs < this._beepActiveUntilMs ? BuzzerMode.EXCUSE_ME : BuzzerMode.NONE,
          ledMode: LedMode.DOUBLE_BLINK_WAIT
        };
      }
    }

    if ((this.state === State.DELIVERING || this.state === State.RETURNING) && obstacle) {
      this._enterBlocked(nowMs);
      return {
        leftMotor: 0,
        rightMotor: 0,
        buzzerMode: BuzzerMode.NONE,
        ledMode: LedMode.DOUBLE_BLINK_WAIT
      };
    }

    if (this.state === State.DELIVERING) {
      if (this._checkLineLoss(irLeftBlack, irRightBlack, nowMs)) {
        return {
          leftMotor: 0,
          rightMotor: 0,
          buzzerMode: BuzzerMode.FAILSAFE_ALERT,
          ledMode: LedMode.FAST_BLINK_ALERT
        };
      }
      if (this._detectMarkerRisingEdge(bothBlack, activeDt)) {
        this.markersCrossed += 1;
        if (this.markersCrossed === this.currentTarget) {
          this.state = State.ARRIVED;
          this._stateEnterMs = nowMs;
          this._lineLossStartMs = null;
          this.lineLossMs = 0;
          return {
            leftMotor: 0,
            rightMotor: 0,
            buzzerMode: BuzzerMode.ARRIVED_CHIME,
            ledMode: LedMode.DOUBLE_BLINK_WAIT
          };
        }
      }
      var steerD = this._computeLineSteering(irLeftBlack, irRightBlack);
      return {
        leftMotor: steerD.leftMotor,
        rightMotor: steerD.rightMotor,
        buzzerMode: BuzzerMode.NONE,
        ledMode: LedMode.SLOW_BLINK_ACTIVE
      };
    }

    if (this.state === State.ARRIVED) {
      if ((nowMs - this._stateEnterMs) >= cfg.ARRIVED_DWELL_MS) {
        this.state = State.WAITING_FOR_PICKUP;
        this._stateEnterMs = nowMs;
        this.pickupRemainingMs = cfg.PICKUP_TIMEOUT_MS;
      }
      return {
        leftMotor: 0,
        rightMotor: 0,
        buzzerMode: BuzzerMode.ARRIVED_CHIME,
        ledMode: LedMode.DOUBLE_BLINK_WAIT
      };
    }

    if (this.state === State.WAITING_FOR_PICKUP) {
      var waitElapsed = Math.max(0, nowMs - this._stateEnterMs);
      this.pickupRemainingMs = Math.max(0, cfg.PICKUP_TIMEOUT_MS - waitElapsed);
      if (trayReleased || waitElapsed >= cfg.PICKUP_TIMEOUT_MS) {
        this.pickupRemainingMs = 0;
        if (this.currentTargetIndex + 1 < this.targets.length) {
          this.currentTargetIndex += 1;
          this.currentTarget = this.targets[this.currentTargetIndex];
          this.state = State.DELIVERING;
          this._stateEnterMs = nowMs;
          this._departingMarkerGuard = bothBlack;
          this._prevBothBlack = bothBlack;
          this._markerCooldownMs = 0;
          this._lineLossStartMs = null;
          this.lineLossMs = 0;
        } else {
          this.returnMarkersRemaining = this.currentTarget;
          this.currentTarget = 0;
          this.state = State.RETURNING;
          this._stateEnterMs = nowMs;
          this._turningAround = true;
          this._turnElapsedMs = 0;
          this._lineLossStartMs = null;
          this.lineLossMs = 0;
          return {
            leftMotor: cfg.SPIN_SPEED,
            rightMotor: -cfg.SPIN_SPEED,
            buzzerMode: BuzzerMode.NONE,
            ledMode: LedMode.SLOW_BLINK_ACTIVE
          };
        }
      }
      return {
        leftMotor: 0,
        rightMotor: 0,
        buzzerMode: BuzzerMode.NONE,
        ledMode: LedMode.DOUBLE_BLINK_WAIT
      };
    }

    if (this.state === State.RETURNING) {
      if (this._turningAround) {
        this._turnElapsedMs += activeDt;
        if (this._turnElapsedMs >= cfg.TURN_MIN_MS && (irLeftBlack || irRightBlack)) {
          this._turningAround = false;
          this._departingMarkerGuard = bothBlack;
          this._prevBothBlack = bothBlack;
          this._markerCooldownMs = 0;
          this._lineLossStartMs = null;
          this.lineLossMs = 0;
          activeDt = 0;
        } else if (this._turnElapsedMs >= cfg.TURN_TIMEOUT_MS) {
          this.state = State.FAILSAFE;
          this.failsafeReason = 'turn_timeout';
          return {
            leftMotor: 0,
            rightMotor: 0,
            buzzerMode: BuzzerMode.FAILSAFE_ALERT,
            ledMode: LedMode.FAST_BLINK_ALERT
          };
        } else {
          return {
            leftMotor: cfg.SPIN_SPEED,
            rightMotor: -cfg.SPIN_SPEED,
            buzzerMode: BuzzerMode.NONE,
            ledMode: LedMode.SLOW_BLINK_ACTIVE
          };
        }
      }

      if (this._checkLineLoss(irLeftBlack, irRightBlack, nowMs)) {
        return {
          leftMotor: 0,
          rightMotor: 0,
          buzzerMode: BuzzerMode.FAILSAFE_ALERT,
          ledMode: LedMode.FAST_BLINK_ALERT
        };
      }

      if (this._detectMarkerRisingEdge(bothBlack, activeDt)) {
        this.returnMarkersRemaining = Math.max(0, this.returnMarkersRemaining - 1);
        if (this.returnMarkersRemaining === 0) {
          this.lastTripTimeMs = Math.max(0, nowMs - this._tripStartMs);
          this._resetInternal(nowMs);
          return {
            leftMotor: 0,
            rightMotor: 0,
            buzzerMode: BuzzerMode.COMPLETE_CHIME,
            ledMode: LedMode.SOLID_IDLE
          };
        }
      }

      var steerR = this._computeLineSteering(irLeftBlack, irRightBlack);
      return {
        leftMotor: steerR.leftMotor,
        rightMotor: steerR.rightMotor,
        buzzerMode: BuzzerMode.NONE,
        ledMode: LedMode.SLOW_BLINK_ACTIVE
      };
    }

    return {
      leftMotor: 0,
      rightMotor: 0,
      buzzerMode: BuzzerMode.NONE,
      ledMode: LedMode.SOLID_IDLE
    };
  };

  DeliveryController.prototype.getStatus = function () {
    return {
      state: this.state,
      mode: this.mode,
      targets: this.targets.slice(),
      currentTargetIndex: this.currentTargetIndex,
      currentTarget: this.currentTarget,
      markersCrossed: this.markersCrossed,
      returnMarkersRemaining: this.returnMarkersRemaining,
      tripTimeMs: this.tripTimeMs,
      lastTripTimeMs: this.lastTripTimeMs,
      sensors: {
        irLeftBlack: this.lastSensors.irLeftBlack,
        irRightBlack: this.lastSensors.irRightBlack,
        distanceCm: this.lastSensors.distanceCm,
        trayReleased: this.lastSensors.trayReleased
      },
      timers: {
        blockedMs: this.blockedMs,
        pickupRemainingMs: this.pickupRemainingMs,
        lineLossMs: this.lineLossMs
      },
      blockedBeepCount: this.blockedBeepCount,
      failsafeReason: this.failsafeReason
    };
  };

  return {
    State: State,
    OrderMode: OrderMode,
    BuzzerMode: BuzzerMode,
    LedMode: LedMode,
    DEFAULT_CONFIG: DEFAULT_CONFIG,
    DeliveryController: DeliveryController
  };
});
