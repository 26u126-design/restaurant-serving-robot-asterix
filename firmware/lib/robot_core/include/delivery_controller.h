#pragma once

#include "robot_types.h"
#include <cstdint>

namespace robot_core {

class DeliveryController {
public:
    explicit DeliveryController(const RobotConfig& config = RobotConfig{}) noexcept;

    // Commands
    CommandResult startSingleOrder(uint8_t table, uint32_t nowMs) noexcept;
    CommandResult startTwoOrder(uint8_t tableA, uint8_t tableB, uint32_t nowMs) noexcept;
    void reset(uint32_t nowMs) noexcept;

    // Periodic step
    RobotOutputs update(const SensorInputs& inputs) noexcept;

    // Observability / Telemetry
    TelemetrySnapshot getTelemetry() const noexcept;
    RobotState getState() const noexcept;
    const RobotConfig& getConfig() const noexcept;
    bool isTurningAround() const noexcept;
    uint32_t getTurnElapsedMs() const noexcept;

private:
    enum class ReturnPhase : uint8_t {
        NONE = 0,
        TURNING_AROUND,
        FOLLOWING_HOME
    };

    static int16_t clampMotor(int32_t value) noexcept;
    bool isValidTable(uint8_t table) const noexcept;
    bool isObstacleDetected(float distanceCm) const noexcept;
    void applyLineFollowing(const SensorInputs& inputs, RobotOutputs& out, uint32_t dt, bool trackLineLoss) noexcept;
    bool updateMarkerDetector(const SensorInputs& inputs, uint32_t dt) noexcept;
    void enterBlocked(RobotOutputs& out) noexcept;
    void enterFailsafe(const char* reason, RobotOutputs& out) noexcept;
    void completeTrip(RobotOutputs& out) noexcept;

    RobotConfig config_{};

    // Core FSM & order state
    RobotState state_                   = RobotState::IDLE;
    RobotState resumeState_             = RobotState::IDLE;
    ReturnPhase returnPhase_            = ReturnPhase::NONE;
    OrderMode mode_                     = OrderMode::NONE;
    std::array<uint8_t, kMaxTargets> targets_{0U, 0U};
    uint8_t targetCount_                = 0U;
    uint8_t currentTargetIndex_         = 0U;
    uint8_t markersCrossed_             = 0U;
    uint8_t returnMarkersRemaining_     = 0U;

    // DT-based timing & debounce state
    bool hasLastUpdate_                 = false;
    uint32_t lastUpdateMs_              = 0U;
    uint32_t tripTimeMs_                = 0U;
    uint32_t lastTripTimeMs_            = 0U;

    bool markerArmed_                   = false;
    bool prevBothBlack_                 = false;
    uint32_t markerCooldownMs_          = 0U;

    uint32_t arrivedElapsedMs_          = 0U;
    uint32_t pickupElapsedMs_           = 0U;
    uint32_t blockedMs_                 = 0U;
    uint32_t blockedCycleMs_            = 0U;
    uint32_t blockedBeepCount_          = 0U;
    uint32_t excuseMeRemainingMs_       = 0U;

    uint32_t turnElapsedMs_             = 0U;
    uint32_t lineLossMs_                = 0U;
    uint32_t completeChimeRemainingMs_  = 0U;

    SensorInputs lastSensors_{};
    const char* failsafeReason_         = "";
};

} // namespace robot_core
