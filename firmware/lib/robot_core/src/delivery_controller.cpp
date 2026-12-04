#include "delivery_controller.h"

#include <algorithm>
#include <cmath>

namespace robot_core {

DeliveryController::DeliveryController(const RobotConfig& config) noexcept
    : config_(config) {}

int16_t DeliveryController::clampMotor(int32_t value) noexcept {
    if (value > 255) {
        return 255;
    }
    if (value < -255) {
        return -255;
    }
    return static_cast<int16_t>(value);
}

bool DeliveryController::isValidTable(uint8_t table) const noexcept {
    return table >= 1U && table <= 3U;
}

bool DeliveryController::isObstacleDetected(float distanceCm) const noexcept {
    return std::isfinite(distanceCm) &&
           distanceCm > 0.0f &&
           distanceCm < config_.maxValidDistanceCm &&
           distanceCm < config_.obstacleThresholdCm;
}

CommandResult DeliveryController::startSingleOrder(uint8_t table, uint32_t nowMs) noexcept {
    if (!isValidTable(table)) {
        return CommandResult::ERR_INVALID_TABLE;
    }
    if (state_ != RobotState::IDLE) {
        return CommandResult::ERR_BUSY;
    }

    mode_ = OrderMode::SINGLE;
    targets_ = {table, 0U};
    targetCount_ = 1U;
    currentTargetIndex_ = 0U;
    markersCrossed_ = 0U;
    returnMarkersRemaining_ = 0U;

    state_ = RobotState::DELIVERING;
    resumeState_ = RobotState::IDLE;
    returnPhase_ = ReturnPhase::NONE;

    hasLastUpdate_ = true;
    lastUpdateMs_ = nowMs;
    tripTimeMs_ = 0U;

    markerArmed_ = false;
    prevBothBlack_ = true;
    markerCooldownMs_ = 0U;

    arrivedElapsedMs_ = 0U;
    pickupElapsedMs_ = 0U;
    blockedMs_ = 0U;
    blockedCycleMs_ = 0U;
    blockedBeepCount_ = 0U;
    excuseMeRemainingMs_ = 0U;
    turnElapsedMs_ = 0U;
    lineLossMs_ = 0U;
    completeChimeRemainingMs_ = 0U;
    failsafeReason_ = "";

    return CommandResult::OK;
}

CommandResult DeliveryController::startTwoOrder(uint8_t tableA, uint8_t tableB, uint32_t nowMs) noexcept {
    if (!isValidTable(tableA) || !isValidTable(tableB)) {
        return CommandResult::ERR_INVALID_TABLE;
    }
    if (tableA == tableB) {
        return CommandResult::ERR_DUPLICATE_TABLE;
    }
    if (state_ != RobotState::IDLE) {
        return CommandResult::ERR_BUSY;
    }

    const uint8_t first = std::min(tableA, tableB);
    const uint8_t second = std::max(tableA, tableB);

    mode_ = OrderMode::TWO;
    targets_ = {first, second};
    targetCount_ = 2U;
    currentTargetIndex_ = 0U;
    markersCrossed_ = 0U;
    returnMarkersRemaining_ = 0U;

    state_ = RobotState::DELIVERING;
    resumeState_ = RobotState::IDLE;
    returnPhase_ = ReturnPhase::NONE;

    hasLastUpdate_ = true;
    lastUpdateMs_ = nowMs;
    tripTimeMs_ = 0U;

    markerArmed_ = false;
    prevBothBlack_ = true;
    markerCooldownMs_ = 0U;

    arrivedElapsedMs_ = 0U;
    pickupElapsedMs_ = 0U;
    blockedMs_ = 0U;
    blockedCycleMs_ = 0U;
    blockedBeepCount_ = 0U;
    excuseMeRemainingMs_ = 0U;
    turnElapsedMs_ = 0U;
    lineLossMs_ = 0U;
    completeChimeRemainingMs_ = 0U;
    failsafeReason_ = "";

    return CommandResult::OK;
}

void DeliveryController::reset(uint32_t nowMs) noexcept {
    state_ = RobotState::IDLE;
    resumeState_ = RobotState::IDLE;
    returnPhase_ = ReturnPhase::NONE;
    mode_ = OrderMode::NONE;
    targets_ = {0U, 0U};
    targetCount_ = 0U;
    currentTargetIndex_ = 0U;
    markersCrossed_ = 0U;
    returnMarkersRemaining_ = 0U;

    hasLastUpdate_ = true;
    lastUpdateMs_ = nowMs;
    tripTimeMs_ = 0U;

    markerArmed_ = false;
    prevBothBlack_ = false;
    markerCooldownMs_ = 0U;

    arrivedElapsedMs_ = 0U;
    pickupElapsedMs_ = 0U;
    blockedMs_ = 0U;
    blockedCycleMs_ = 0U;
    blockedBeepCount_ = 0U;
    excuseMeRemainingMs_ = 0U;
    turnElapsedMs_ = 0U;
    lineLossMs_ = 0U;
    completeChimeRemainingMs_ = 0U;
    lastSensors_ = SensorInputs{};
    failsafeReason_ = "";
}

void DeliveryController::applyLineFollowing(
    const SensorInputs& inputs,
    RobotOutputs& out,
    uint32_t dt,
    bool trackLineLoss
) noexcept {
    const int16_t base = clampMotor(config_.baseSpeed);
    const int16_t fast = clampMotor(config_.steerFastSpeed);
    const int16_t slow = clampMotor(config_.steerSlowSpeed);

    if (inputs.irLeftBlack && !inputs.irRightBlack) {
        out.leftMotor = slow;
        out.rightMotor = fast;
        lineLossMs_ = 0U;
    } else if (!inputs.irLeftBlack && inputs.irRightBlack) {
        out.leftMotor = fast;
        out.rightMotor = slow;
        lineLossMs_ = 0U;
    } else if (inputs.irLeftBlack && inputs.irRightBlack) {
        out.leftMotor = base;
        out.rightMotor = base;
        lineLossMs_ = 0U;
    } else {
        out.leftMotor = base;
        out.rightMotor = base;
        if (trackLineLoss && config_.failsafeOnBothWhite) {
            lineLossMs_ += dt;
        }
    }
}

bool DeliveryController::updateMarkerDetector(const SensorInputs& inputs, uint32_t dt) noexcept {
    markerCooldownMs_ = (markerCooldownMs_ > dt) ? (markerCooldownMs_ - dt) : 0U;

    const bool bothBlack = inputs.irLeftBlack && inputs.irRightBlack;
    bool counted = false;

    if (!bothBlack) {
        markerArmed_ = true;
    } else if (!prevBothBlack_ && markerArmed_ && markerCooldownMs_ == 0U) {
        counted = true;
        markerArmed_ = false;
        markerCooldownMs_ = config_.markerDebounceMs;
    }

    prevBothBlack_ = bothBlack;
    return counted;
}

void DeliveryController::enterBlocked(RobotOutputs& out) noexcept {
    resumeState_ = state_;
    state_ = RobotState::BLOCKED;
    blockedMs_ = 0U;
    blockedCycleMs_ = 0U;
    blockedBeepCount_ = 0U;
    excuseMeRemainingMs_ = 0U;

    out.leftMotor = 0;
    out.rightMotor = 0;
    out.buzzerMode = BuzzerMode::NONE;
    out.ledMode = LedMode::DOUBLE_BLINK_WAIT;
}

void DeliveryController::enterFailsafe(const char* reason, RobotOutputs& out) noexcept {
    state_ = RobotState::FAILSAFE;
    failsafeReason_ = (reason != nullptr) ? reason : "";

    out.leftMotor = 0;
    out.rightMotor = 0;
    out.buzzerMode = BuzzerMode::FAILSAFE_ALERT;
    out.ledMode = LedMode::FAST_BLINK_ALERT;
}

void DeliveryController::completeTrip(RobotOutputs& out) noexcept {
    lastTripTimeMs_ = tripTimeMs_;
    tripTimeMs_ = 0U;

    state_ = RobotState::IDLE;
    resumeState_ = RobotState::IDLE;
    returnPhase_ = ReturnPhase::NONE;
    mode_ = OrderMode::NONE;
    targets_ = {0U, 0U};
    targetCount_ = 0U;
    currentTargetIndex_ = 0U;
    markersCrossed_ = 0U;
    returnMarkersRemaining_ = 0U;
    lineLossMs_ = 0U;
    markerArmed_ = false;
    prevBothBlack_ = false;
    markerCooldownMs_ = 0U;

    completeChimeRemainingMs_ = config_.completeChimeMs;

    out.leftMotor = 0;
    out.rightMotor = 0;
    out.buzzerMode = (config_.completeChimeMs > 0U) ? BuzzerMode::COMPLETE_CHIME : BuzzerMode::NONE;
    out.ledMode = LedMode::SOLID_IDLE;
}

RobotOutputs DeliveryController::update(const SensorInputs& inputs) noexcept {
    uint32_t dt = 0U;
    if (!hasLastUpdate_) {
        lastUpdateMs_ = inputs.nowMs;
        hasLastUpdate_ = true;
    } else {
        const uint32_t diff = inputs.nowMs - lastUpdateMs_;
        if (diff <= 0x80000000u) {
            dt = diff;
            lastUpdateMs_ = inputs.nowMs;
        }
    }
    lastSensors_ = inputs;

    RobotOutputs out{};

    if (state_ == RobotState::IDLE) {
        completeChimeRemainingMs_ = (completeChimeRemainingMs_ > dt) ? (completeChimeRemainingMs_ - dt) : 0U;
        out.leftMotor = 0;
        out.rightMotor = 0;
        out.buzzerMode = (completeChimeRemainingMs_ > 0U) ? BuzzerMode::COMPLETE_CHIME : BuzzerMode::NONE;
        out.ledMode = LedMode::SOLID_IDLE;
        return out;
    }

    if (state_ == RobotState::FAILSAFE) {
        out.leftMotor = 0;
        out.rightMotor = 0;
        out.buzzerMode = BuzzerMode::FAILSAFE_ALERT;
        out.ledMode = LedMode::FAST_BLINK_ALERT;
        return out;
    }

    // Active trip states: DELIVERING, ARRIVED, WAITING_FOR_PICKUP, RETURNING, BLOCKED
    tripTimeMs_ += dt;

    if (state_ == RobotState::BLOCKED) {
        if (!isObstacleDetected(inputs.distanceCm)) {
            state_ = resumeState_;
            blockedMs_ = 0U;
            blockedCycleMs_ = 0U;
            blockedBeepCount_ = 0U;
            excuseMeRemainingMs_ = 0U;
            // Fall through to execute resumed state on this same tick
        } else {
            blockedMs_ += dt;
            blockedCycleMs_ += dt;
            excuseMeRemainingMs_ = (excuseMeRemainingMs_ > dt) ? (excuseMeRemainingMs_ - dt) : 0U;

            if (config_.blockedWaitMs > 0U && blockedCycleMs_ >= config_.blockedWaitMs) {
                const uint32_t rings = blockedCycleMs_ / config_.blockedWaitMs;
                const uint32_t remainder = blockedCycleMs_ % config_.blockedWaitMs;
                blockedCycleMs_ = remainder;
                blockedBeepCount_ += rings;
                excuseMeRemainingMs_ = (remainder < config_.excuseMeBeepMs)
                    ? (config_.excuseMeBeepMs - remainder)
                    : 0U;
            }

            out.leftMotor = 0;
            out.rightMotor = 0;
            out.buzzerMode = (excuseMeRemainingMs_ > 0U) ? BuzzerMode::EXCUSE_ME : BuzzerMode::NONE;
            out.ledMode = LedMode::DOUBLE_BLINK_WAIT;
            return out;
        }
    }

    if (state_ == RobotState::DELIVERING) {
        if (isObstacleDetected(inputs.distanceCm)) {
            enterBlocked(out);
            return out;
        }

        applyLineFollowing(inputs, out, dt, true);
        if (config_.failsafeOnBothWhite && lineLossMs_ > config_.lineLossFailsafeMs) {
            enterFailsafe("Line lost for > 1000 ms", out);
            return out;
        }

        if (updateMarkerDetector(inputs, dt)) {
            ++markersCrossed_;
            if (currentTargetIndex_ < targetCount_ && markersCrossed_ == targets_[currentTargetIndex_]) {
                state_ = RobotState::ARRIVED;
                arrivedElapsedMs_ = 0U;
                lineLossMs_ = 0U;
                out.leftMotor = 0;
                out.rightMotor = 0;
                out.buzzerMode = BuzzerMode::ARRIVED_CHIME;
                out.ledMode = LedMode::DOUBLE_BLINK_WAIT;
                return out;
            }
        }

        out.buzzerMode = BuzzerMode::NONE;
        out.ledMode = LedMode::SLOW_BLINK_ACTIVE;
        return out;
    }

    if (state_ == RobotState::ARRIVED) {
        arrivedElapsedMs_ += dt;
        out.leftMotor = 0;
        out.rightMotor = 0;
        out.ledMode = LedMode::DOUBLE_BLINK_WAIT;

        if (arrivedElapsedMs_ >= config_.arrivedDwellMs) {
            state_ = RobotState::WAITING_FOR_PICKUP;
            pickupElapsedMs_ = 0U;
            out.buzzerMode = BuzzerMode::NONE;
        } else {
            out.buzzerMode = BuzzerMode::ARRIVED_CHIME;
        }
        return out;
    }

    if (state_ == RobotState::WAITING_FOR_PICKUP) {
        pickupElapsedMs_ += dt;
        out.leftMotor = 0;
        out.rightMotor = 0;
        out.buzzerMode = BuzzerMode::NONE;
        out.ledMode = LedMode::DOUBLE_BLINK_WAIT;

        if (inputs.trayReleased || pickupElapsedMs_ >= config_.pickupTimeoutMs) {
            pickupElapsedMs_ = 0U;
            if (currentTargetIndex_ + 1U < targetCount_) {
                ++currentTargetIndex_;
                state_ = RobotState::DELIVERING;
                markerArmed_ = false;
                prevBothBlack_ = true;
                markerCooldownMs_ = 0U;
                lineLossMs_ = 0U;
                if (isObstacleDetected(inputs.distanceCm)) {
                    enterBlocked(out);
                } else {
                    applyLineFollowing(inputs, out, 0U, false);
                    out.buzzerMode = BuzzerMode::NONE;
                    out.ledMode = LedMode::SLOW_BLINK_ACTIVE;
                }
            } else {
                state_ = RobotState::RETURNING;
                returnPhase_ = ReturnPhase::TURNING_AROUND;
                returnMarkersRemaining_ = (targetCount_ > 0U) ? targets_[targetCount_ - 1U] : 0U;
                turnElapsedMs_ = 0U;
                lineLossMs_ = 0U;
                if (isObstacleDetected(inputs.distanceCm)) {
                    enterBlocked(out);
                } else {
                    const int16_t pivot = clampMotor(config_.pivotSpeed);
                    out.leftMotor = clampMotor(-static_cast<int32_t>(pivot));
                    out.rightMotor = pivot;
                    out.buzzerMode = BuzzerMode::NONE;
                    out.ledMode = LedMode::SLOW_BLINK_ACTIVE;
                }
            }
        }
        return out;
    }

    if (state_ == RobotState::RETURNING) {
        if (isObstacleDetected(inputs.distanceCm)) {
            enterBlocked(out);
            return out;
        }

        if (returnPhase_ == ReturnPhase::TURNING_AROUND) {
            lineLossMs_ = 0U;
            turnElapsedMs_ += dt;

            const int16_t pivot = clampMotor(config_.pivotSpeed);
            out.leftMotor = clampMotor(-static_cast<int32_t>(pivot));
            out.rightMotor = pivot;
            out.buzzerMode = BuzzerMode::NONE;
            out.ledMode = LedMode::SLOW_BLINK_ACTIVE;

            if (turnElapsedMs_ >= config_.turnMinMs && (inputs.irLeftBlack || inputs.irRightBlack)) {
                returnPhase_ = ReturnPhase::FOLLOWING_HOME;
                markerArmed_ = false;
                prevBothBlack_ = true;
                markerCooldownMs_ = config_.markerDebounceMs;
                lineLossMs_ = 0U;
                applyLineFollowing(inputs, out, 0U, false);
            } else if (turnElapsedMs_ >= config_.turnTimeoutMs) {
                enterFailsafe("Turnaround timeout: failed to reacquire line", out);
            }
            return out;
        }

        // ReturnPhase::FOLLOWING_HOME
        applyLineFollowing(inputs, out, dt, true);
        if (config_.failsafeOnBothWhite && lineLossMs_ > config_.lineLossFailsafeMs) {
            enterFailsafe("Line lost for > 1000 ms", out);
            return out;
        }

        if (updateMarkerDetector(inputs, dt)) {
            if (returnMarkersRemaining_ > 0U) {
                --returnMarkersRemaining_;
            }
            if (returnMarkersRemaining_ == 0U) {
                completeTrip(out);
                return out;
            }
        }

        out.buzzerMode = BuzzerMode::NONE;
        out.ledMode = LedMode::SLOW_BLINK_ACTIVE;
        return out;
    }

    return out;
}

TelemetrySnapshot DeliveryController::getTelemetry() const noexcept {
    TelemetrySnapshot snap{};
    snap.state = state_;
    snap.mode = mode_;
    snap.targets = targets_;
    snap.targetCount = targetCount_;
    snap.currentTargetIndex = currentTargetIndex_;

    const bool outboundTargetActive =
        (state_ == RobotState::DELIVERING ||
         state_ == RobotState::ARRIVED ||
         state_ == RobotState::WAITING_FOR_PICKUP ||
         (state_ == RobotState::BLOCKED && resumeState_ == RobotState::DELIVERING));
    snap.currentTarget = (outboundTargetActive && currentTargetIndex_ < targetCount_)
                             ? targets_[currentTargetIndex_]
                             : 0U;

    snap.markersCrossed = markersCrossed_;
    snap.returnMarkersRemaining = returnMarkersRemaining_;
    snap.tripTimeMs = tripTimeMs_;
    snap.lastTripTimeMs = lastTripTimeMs_;
    snap.sensors = lastSensors_;

    snap.timers.blockedMs = (state_ == RobotState::BLOCKED) ? blockedMs_ : 0U;
    if (state_ == RobotState::WAITING_FOR_PICKUP) {
        snap.timers.pickupRemainingMs =
            (pickupElapsedMs_ >= config_.pickupTimeoutMs) ? 0U : (config_.pickupTimeoutMs - pickupElapsedMs_);
    } else {
        snap.timers.pickupRemainingMs = 0U;
    }

    const bool showLineLoss =
        (state_ == RobotState::DELIVERING ||
         (state_ == RobotState::RETURNING && returnPhase_ == ReturnPhase::FOLLOWING_HOME) ||
         state_ == RobotState::BLOCKED ||
         state_ == RobotState::FAILSAFE);
    snap.timers.lineLossMs = showLineLoss ? lineLossMs_ : 0U;

    snap.blockedBeepCount = (state_ == RobotState::BLOCKED) ? blockedBeepCount_ : 0U;
    snap.failsafeReason = (failsafeReason_ != nullptr) ? failsafeReason_ : "";

    return snap;
}

RobotState DeliveryController::getState() const noexcept {
    return state_;
}

const RobotConfig& DeliveryController::getConfig() const noexcept {
    return config_;
}

bool DeliveryController::isTurningAround() const noexcept {
    return state_ == RobotState::RETURNING && returnPhase_ == ReturnPhase::TURNING_AROUND;
}

uint32_t DeliveryController::getTurnElapsedMs() const noexcept {
    return turnElapsedMs_;
}

} // namespace robot_core
