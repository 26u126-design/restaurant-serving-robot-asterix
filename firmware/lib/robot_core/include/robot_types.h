#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace robot_core {

inline constexpr std::size_t kMaxTargets = 2;

enum class RobotState : uint8_t {
    IDLE = 0,
    DELIVERING,
    ARRIVED,
    WAITING_FOR_PICKUP,
    RETURNING,
    BLOCKED,
    FAILSAFE
};

enum class OrderMode : uint8_t {
    NONE = 0,
    SINGLE,
    TWO
};

enum class BuzzerMode : uint8_t {
    NONE = 0,
    EXCUSE_ME,
    ARRIVED_CHIME,
    COMPLETE_CHIME,
    FAILSAFE_ALERT
};

enum class LedMode : uint8_t {
    SOLID_IDLE = 0,
    SLOW_BLINK_ACTIVE,
    DOUBLE_BLINK_WAIT,
    FAST_BLINK_ALERT
};

enum class CommandResult : uint8_t {
    OK = 0,
    ERR_BUSY,
    ERR_INVALID_TABLE,
    ERR_DUPLICATE_TABLE
};

constexpr const char* toString(RobotState state) noexcept {
    switch (state) {
        case RobotState::IDLE:               return "idle";
        case RobotState::DELIVERING:         return "delivering";
        case RobotState::ARRIVED:            return "arrived";
        case RobotState::WAITING_FOR_PICKUP: return "waiting_for_pickup";
        case RobotState::RETURNING:          return "returning";
        case RobotState::BLOCKED:            return "blocked";
        case RobotState::FAILSAFE:           return "failsafe";
    }
    return "idle";
}

constexpr const char* toString(OrderMode mode) noexcept {
    switch (mode) {
        case OrderMode::NONE:   return "none";
        case OrderMode::SINGLE: return "single";
        case OrderMode::TWO:    return "two";
    }
    return "none";
}

constexpr const char* toString(BuzzerMode mode) noexcept {
    switch (mode) {
        case BuzzerMode::NONE:           return "none";
        case BuzzerMode::EXCUSE_ME:      return "excuse_me";
        case BuzzerMode::ARRIVED_CHIME:  return "arrived_chime";
        case BuzzerMode::COMPLETE_CHIME: return "complete_chime";
        case BuzzerMode::FAILSAFE_ALERT: return "failsafe_alert";
    }
    return "none";
}

constexpr const char* toString(LedMode mode) noexcept {
    switch (mode) {
        case LedMode::SOLID_IDLE:        return "solid_idle";
        case LedMode::SLOW_BLINK_ACTIVE: return "slow_blink_active";
        case LedMode::DOUBLE_BLINK_WAIT: return "double_blink_wait";
        case LedMode::FAST_BLINK_ALERT:  return "fast_blink_alert";
    }
    return "solid_idle";
}

constexpr const char* toString(CommandResult result) noexcept {
    switch (result) {
        case CommandResult::OK:                  return "ok";
        case CommandResult::ERR_BUSY:            return "err_busy";
        case CommandResult::ERR_INVALID_TABLE:   return "err_invalid_table";
        case CommandResult::ERR_DUPLICATE_TABLE: return "err_duplicate_table";
    }
    return "ok";
}

struct RobotConfig {
    // Timing thresholds (ms)
    uint32_t markerDebounceMs       = 500U;
    uint32_t blockedWaitMs          = 5000U;
    uint32_t excuseMeBeepMs         = 500U;
    uint32_t pickupTimeoutMs        = 20000U;
    uint32_t lineLossFailsafeMs     = 1000U;
    uint32_t arrivedDwellMs         = 500U;
    uint32_t completeChimeMs        = 600U;
    uint32_t turnMinMs              = 600U;
    uint32_t turnTimeoutMs          = 4500U;

    // Distance thresholds (cm)
    float obstacleThresholdCm       = 20.0f;
    float maxValidDistanceCm        = 400.0f;

    // Differential drive PWM commands [-255, 255]
    int16_t baseSpeed               = 170;
    int16_t steerFastSpeed          = 170;
    int16_t steerSlowSpeed          = 70;
    int16_t pivotSpeed              = 140;

    // Line-loss failsafe behavior
    bool failsafeOnBothWhite        = true;
};

struct SensorInputs {
    uint32_t nowMs      = 0U;
    bool irLeftBlack    = false;
    bool irRightBlack   = false;
    float distanceCm    = 120.0f;
    bool trayReleased   = false;
};

struct RobotOutputs {
    int16_t leftMotor      = 0;
    int16_t rightMotor     = 0;
    BuzzerMode buzzerMode  = BuzzerMode::NONE;
    LedMode ledMode        = LedMode::SOLID_IDLE;
};

struct TimerSnapshot {
    uint32_t blockedMs         = 0U;
    uint32_t pickupRemainingMs = 0U;
    uint32_t lineLossMs        = 0U;
};

struct TelemetrySnapshot {
    RobotState state                    = RobotState::IDLE;
    OrderMode mode                      = OrderMode::NONE;
    std::array<uint8_t, kMaxTargets> targets{0U, 0U};
    uint8_t targetCount                 = 0U;
    uint8_t currentTargetIndex          = 0U;
    uint8_t currentTarget               = 0U;
    uint8_t markersCrossed              = 0U;
    uint8_t returnMarkersRemaining      = 0U;
    uint32_t tripTimeMs                 = 0U;
    uint32_t lastTripTimeMs             = 0U;
    SensorInputs sensors                = {};
    TimerSnapshot timers                = {};
    uint32_t blockedBeepCount           = 0U;
    const char* failsafeReason          = "";
};

} // namespace robot_core
