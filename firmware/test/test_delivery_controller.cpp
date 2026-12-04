#include "delivery_controller.h"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>

#ifdef PIO_UNIT_TEST
#include <unity.h>
#endif

namespace {

using namespace robot_core;

int gFailures = 0;

void recordFailure(const char* testName, int line, const std::string& msg) {
    ++gFailures;
    std::cerr << "[FAIL] " << testName << " (line " << line << "): " << msg << "\n";
#ifdef PIO_UNIT_TEST
    TEST_FAIL_MESSAGE(msg.c_str());
#endif
}

#define EXPECT_TRUE(testName, cond)                                                     \
    do {                                                                                \
        if (!(cond)) {                                                                  \
            recordFailure((testName), __LINE__, std::string("Expected true: ") + #cond); \
            return;                                                                     \
        }                                                                               \
    } while (false)

#define EXPECT_FALSE(testName, cond)                                                     \
    do {                                                                                 \
        if ((cond)) {                                                                    \
            recordFailure((testName), __LINE__, std::string("Expected false: ") + #cond); \
            return;                                                                      \
        }                                                                                \
    } while (false)

#define EXPECT_EQ(testName, actual, expected)                                           \
    do {                                                                                \
        const auto a_ = (actual);                                                       \
        const auto e_ = (expected);                                                     \
        if (!(a_ == e_)) {                                                              \
            std::ostringstream oss_;                                                    \
            oss_ << "Expected " << #actual << " == " << #expected;                      \
            recordFailure((testName), __LINE__, oss_.str());                            \
            return;                                                                     \
        }                                                                               \
    } while (false)

#define EXPECT_STREQ(testName, actual, expected)                                        \
    do {                                                                                \
        const char* a_ = (actual);                                                      \
        const char* e_ = (expected);                                                    \
        if (a_ == nullptr || e_ == nullptr || std::strcmp(a_, e_) != 0) {               \
            std::ostringstream oss_;                                                    \
            oss_ << "Expected \"" << (e_ ? e_ : "<null>") << "\", got \""               \
                 << (a_ ? a_ : "<null>") << "\"";                                       \
            recordFailure((testName), __LINE__, oss_.str());                            \
            return;                                                                     \
        }                                                                               \
    } while (false)

SensorInputs makeInputs(
    uint32_t nowMs,
    bool irLeftBlack,
    bool irRightBlack,
    float distanceCm = 120.0f,
    bool trayReleased = false
) {
    SensorInputs in{};
    in.nowMs = nowMs;
    in.irLeftBlack = irLeftBlack;
    in.irRightBlack = irRightBlack;
    in.distanceCm = distanceCm;
    in.trayReleased = trayReleased;
    return in;
}

// Helper: advance from Kitchen (or Stop-1) across 1 marker and arrive or pass.
// Assumes robot is currently in DELIVERING or RETURNING(FOLLOWING_HOME).
void crossSingleMarker(DeliveryController& dc, uint32_t& t, uint32_t stepMs = 50U) {
    t += stepMs;
    dc.update(makeInputs(t, true, false)); // !bothBlack -> arm
    t += 500U; // ensure >= 500ms cooldown cleared
    dc.update(makeInputs(t, true, true));  // rising edge -> count marker
}

// Helper: complete ARRIVED (500ms) -> WAITING_FOR_PICKUP -> lift tray
void completeStopViaTrayLift(DeliveryController& dc, uint32_t& t, bool keepBothBlack = true) {
    t += 500U;
    dc.update(makeInputs(t, keepBothBlack, keepBothBlack, 120.0f, false)); // ARRIVED -> WAITING_FOR_PICKUP
    t += 100U;
    dc.update(makeInputs(t, keepBothBlack, keepBothBlack, 120.0f, true));  // pickup via tray lift
}

// Helper: complete 180-degree turnaround (600ms + line reacquisition)
void completeTurnaround(DeliveryController& dc, uint32_t& t) {
    t += 600U;
    dc.update(makeInputs(t, true, true, 120.0f, true));
}

// T01: Initial state & invalid commands
void test_T01_initial_state_and_invalid_commands() {
    const char* name = "T01_initial_state_and_invalid_commands";
    DeliveryController dc;
    const TelemetrySnapshot snap0 = dc.getTelemetry();
    EXPECT_EQ(name, snap0.state, RobotState::IDLE);
    EXPECT_STREQ(name, toString(snap0.state), "idle");
    EXPECT_STREQ(name, toString(snap0.mode), "none");

    const RobotOutputs out0 = dc.update(makeInputs(0U, false, false));
    EXPECT_EQ(name, out0.leftMotor, static_cast<int16_t>(0));
    EXPECT_EQ(name, out0.rightMotor, static_cast<int16_t>(0));
    EXPECT_EQ(name, out0.ledMode, LedMode::SOLID_IDLE);
    EXPECT_EQ(name, out0.buzzerMode, BuzzerMode::NONE);

    EXPECT_EQ(name, dc.startSingleOrder(0U, 10U), CommandResult::ERR_INVALID_TABLE);
    EXPECT_EQ(name, dc.startSingleOrder(4U, 10U), CommandResult::ERR_INVALID_TABLE);
    EXPECT_EQ(name, dc.startTwoOrder(2U, 2U, 10U), CommandResult::ERR_DUPLICATE_TABLE);
    EXPECT_EQ(name, dc.startTwoOrder(0U, 1U, 10U), CommandResult::ERR_INVALID_TABLE);
    EXPECT_EQ(name, dc.startTwoOrder(1U, 4U, 10U), CommandResult::ERR_INVALID_TABLE);
    EXPECT_EQ(name, dc.getState(), RobotState::IDLE);

    EXPECT_EQ(name, dc.startSingleOrder(2U, 20U), CommandResult::OK);
    EXPECT_EQ(name, dc.getState(), RobotState::DELIVERING);
    EXPECT_EQ(name, dc.startSingleOrder(1U, 30U), CommandResult::ERR_BUSY);
    EXPECT_EQ(name, dc.startTwoOrder(1U, 3U, 30U), CommandResult::ERR_BUSY);
}

// T02: Left steer (irLeftBlack=true, irRightBlack=false)
void test_T02_left_steer() {
    const char* name = "T02_left_steer";
    DeliveryController dc;
    EXPECT_EQ(name, dc.startSingleOrder(1U, 0U), CommandResult::OK);

    const RobotOutputs out = dc.update(makeInputs(50U, true, false));
    EXPECT_EQ(name, out.leftMotor, dc.getConfig().steerSlowSpeed);
    EXPECT_EQ(name, out.rightMotor, dc.getConfig().steerFastSpeed);
    EXPECT_EQ(name, out.ledMode, LedMode::SLOW_BLINK_ACTIVE);
    EXPECT_EQ(name, dc.getTelemetry().timers.lineLossMs, 0U);
}

// T03: Right steer (irLeftBlack=false, irRightBlack=true)
void test_T03_right_steer() {
    const char* name = "T03_right_steer";
    DeliveryController dc;
    EXPECT_EQ(name, dc.startSingleOrder(1U, 0U), CommandResult::OK);

    const RobotOutputs out = dc.update(makeInputs(50U, false, true));
    EXPECT_EQ(name, out.leftMotor, dc.getConfig().steerFastSpeed);
    EXPECT_EQ(name, out.rightMotor, dc.getConfig().steerSlowSpeed);
    EXPECT_EQ(name, out.ledMode, LedMode::SLOW_BLINK_ACTIVE);
    EXPECT_EQ(name, dc.getTelemetry().timers.lineLossMs, 0U);
}

// T04: Both black & both white coast (< 1000 ms)
void test_T04_both_black_and_coast() {
    const char* name = "T04_both_black_and_coast";
    DeliveryController dc;
    EXPECT_EQ(name, dc.startSingleOrder(2U, 0U), CommandResult::OK);

    const RobotOutputs outBlack = dc.update(makeInputs(50U, true, true));
    EXPECT_EQ(name, outBlack.leftMotor, dc.getConfig().baseSpeed);
    EXPECT_EQ(name, outBlack.rightMotor, dc.getConfig().baseSpeed);
    EXPECT_EQ(name, dc.getTelemetry().timers.lineLossMs, 0U);

    const RobotOutputs outWhite = dc.update(makeInputs(550U, false, false));
    EXPECT_EQ(name, outWhite.leftMotor, dc.getConfig().baseSpeed);
    EXPECT_EQ(name, outWhite.rightMotor, dc.getConfig().baseSpeed);
    EXPECT_EQ(name, dc.getState(), RobotState::DELIVERING);
    EXPECT_EQ(name, dc.getTelemetry().timers.lineLossMs, 500U);
}

// T05: Kitchen departure guard (bothBlack == true for 800 ms from t=0)
void test_T05_kitchen_departure_guard() {
    const char* name = "T05_kitchen_departure_guard";
    DeliveryController dc;
    EXPECT_EQ(name, dc.startSingleOrder(2U, 0U), CommandResult::OK);

    for (uint32_t t = 100U; t <= 800U; t += 100U) {
        dc.update(makeInputs(t, true, true));
        EXPECT_EQ(name, dc.getTelemetry().markersCrossed, static_cast<uint8_t>(0U));
        EXPECT_EQ(name, dc.getState(), RobotState::DELIVERING);
    }

    // Leave Kitchen marker, then cross Marker 1
    dc.update(makeInputs(900U, true, false));
    dc.update(makeInputs(1000U, true, true));
    EXPECT_EQ(name, dc.getTelemetry().markersCrossed, static_cast<uint8_t>(1U));
    EXPECT_EQ(name, dc.getState(), RobotState::DELIVERING);
}

// T06: Wide-tape / slow crawl (bothBlack held 1500 ms continuously counts once)
void test_T06_wide_tape_single_count() {
    const char* name = "T06_wide_tape_single_count";
    DeliveryController dc;
    EXPECT_EQ(name, dc.startSingleOrder(3U, 0U), CommandResult::OK);

    dc.update(makeInputs(50U, true, false)); // arm
    for (uint32_t t = 100U; t <= 1600U; t += 100U) {
        dc.update(makeInputs(t, true, true));
        EXPECT_EQ(name, dc.getTelemetry().markersCrossed, static_cast<uint8_t>(1U));
    }
}

// T07: Bounce rejection within 500 ms vs valid marker after >= 500 ms
void test_T07_marker_debounce_bounce_rejection() {
    const char* name = "T07_marker_debounce_bounce_rejection";
    DeliveryController dc;
    EXPECT_EQ(name, dc.startSingleOrder(3U, 0U), CommandResult::OK);

    dc.update(makeInputs(100U, true, false)); // arm
    dc.update(makeInputs(200U, true, true));  // Marker 1 counted at t=200
    EXPECT_EQ(name, dc.getTelemetry().markersCrossed, static_cast<uint8_t>(1U));

    // Flicker off at t=250, bounce back on at t=450 (< 500 ms since t=200) -> ignored
    dc.update(makeInputs(250U, true, false));
    dc.update(makeInputs(450U, true, true));
    EXPECT_EQ(name, dc.getTelemetry().markersCrossed, static_cast<uint8_t>(1U));

    // Off at t=500, valid Marker 2 at t=750 (550 ms >= 500 ms since t=200) -> counted
    dc.update(makeInputs(500U, true, false));
    dc.update(makeInputs(750U, true, true));
    EXPECT_EQ(name, dc.getTelemetry().markersCrossed, static_cast<uint8_t>(2U));
}

// T08: Single order Table 1 end-to-end
void test_T08_single_order_table_1() {
    const char* name = "T08_single_order_table_1";
    DeliveryController dc;
    EXPECT_EQ(name, dc.startSingleOrder(1U, 0U), CommandResult::OK);
    EXPECT_EQ(name, dc.getTelemetry().mode, OrderMode::SINGLE);
    EXPECT_EQ(name, dc.getTelemetry().currentTarget, static_cast<uint8_t>(1U));

    uint32_t t = 0U;
    crossSingleMarker(dc, t);
    EXPECT_EQ(name, dc.getState(), RobotState::ARRIVED);

    t += 500U;
    dc.update(makeInputs(t, true, true, 120.0f, false));
    EXPECT_EQ(name, dc.getState(), RobotState::WAITING_FOR_PICKUP);

    t += 200U;
    dc.update(makeInputs(t, true, true, 120.0f, true));
    EXPECT_EQ(name, dc.getState(), RobotState::RETURNING);
    EXPECT_TRUE(name, dc.isTurningAround());
    EXPECT_EQ(name, dc.getTelemetry().returnMarkersRemaining, static_cast<uint8_t>(1U));

    completeTurnaround(dc, t);
    EXPECT_EQ(name, dc.getState(), RobotState::RETURNING);
    EXPECT_FALSE(name, dc.isTurningAround());

    // Cross Kitchen marker -> IDLE
    t += 100U;
    dc.update(makeInputs(t, true, false));
    t += 500U;
    const RobotOutputs outDone = dc.update(makeInputs(t, true, true));
    EXPECT_EQ(name, dc.getState(), RobotState::IDLE);
    EXPECT_EQ(name, outDone.buzzerMode, BuzzerMode::COMPLETE_CHIME);
    EXPECT_TRUE(name, dc.getTelemetry().lastTripTimeMs > 0U);
    EXPECT_EQ(name, dc.getTelemetry().tripTimeMs, 0U);
}

// T09: Single order Table 2 end-to-end
void test_T09_single_order_table_2() {
    const char* name = "T09_single_order_table_2";
    DeliveryController dc;
    EXPECT_EQ(name, dc.startSingleOrder(2U, 0U), CommandResult::OK);

    uint32_t t = 0U;
    crossSingleMarker(dc, t); // pass T1
    EXPECT_EQ(name, dc.getState(), RobotState::DELIVERING);
    EXPECT_EQ(name, dc.getTelemetry().markersCrossed, static_cast<uint8_t>(1U));

    crossSingleMarker(dc, t); // arrive T2
    EXPECT_EQ(name, dc.getState(), RobotState::ARRIVED);

    completeStopViaTrayLift(dc, t);
    EXPECT_EQ(name, dc.getState(), RobotState::RETURNING);
    EXPECT_EQ(name, dc.getTelemetry().returnMarkersRemaining, static_cast<uint8_t>(2U));

    completeTurnaround(dc, t);
    crossSingleMarker(dc, t); // T1 (2 -> 1)
    EXPECT_EQ(name, dc.getState(), RobotState::RETURNING);
    EXPECT_EQ(name, dc.getTelemetry().returnMarkersRemaining, static_cast<uint8_t>(1U));

    crossSingleMarker(dc, t); // Kitchen (1 -> 0) -> IDLE
    EXPECT_EQ(name, dc.getState(), RobotState::IDLE);
    EXPECT_TRUE(name, dc.getTelemetry().lastTripTimeMs > 0U);
}

// T10: Single order Table 3 end-to-end
void test_T10_single_order_table_3() {
    const char* name = "T10_single_order_table_3";
    DeliveryController dc;
    EXPECT_EQ(name, dc.startSingleOrder(3U, 0U), CommandResult::OK);

    uint32_t t = 0U;
    crossSingleMarker(dc, t); // T1
    EXPECT_EQ(name, dc.getState(), RobotState::DELIVERING);
    crossSingleMarker(dc, t); // T2
    EXPECT_EQ(name, dc.getState(), RobotState::DELIVERING);
    crossSingleMarker(dc, t); // T3 -> ARRIVED
    EXPECT_EQ(name, dc.getState(), RobotState::ARRIVED);

    completeStopViaTrayLift(dc, t);
    EXPECT_EQ(name, dc.getState(), RobotState::RETURNING);
    EXPECT_EQ(name, dc.getTelemetry().returnMarkersRemaining, static_cast<uint8_t>(3U));

    completeTurnaround(dc, t);
    crossSingleMarker(dc, t); // T2 (3 -> 2)
    EXPECT_EQ(name, dc.getTelemetry().returnMarkersRemaining, static_cast<uint8_t>(2U));
    crossSingleMarker(dc, t); // T1 (2 -> 1)
    EXPECT_EQ(name, dc.getTelemetry().returnMarkersRemaining, static_cast<uint8_t>(1U));
    crossSingleMarker(dc, t); // Kitchen (1 -> 0)
    EXPECT_EQ(name, dc.getState(), RobotState::IDLE);
    EXPECT_TRUE(name, dc.getTelemetry().lastTripTimeMs > 0U);
}

// T11: Two-order unsorted input (3, 1) -> sorted [1, 3]
void test_T11_two_order_unsorted_3_1() {
    const char* name = "T11_two_order_unsorted_3_1";
    DeliveryController dc;
    EXPECT_EQ(name, dc.startTwoOrder(3U, 1U, 0U), CommandResult::OK);

    const TelemetrySnapshot snap0 = dc.getTelemetry();
    EXPECT_EQ(name, snap0.mode, OrderMode::TWO);
    EXPECT_EQ(name, snap0.targetCount, static_cast<uint8_t>(2U));
    EXPECT_EQ(name, snap0.targets[0], static_cast<uint8_t>(1U));
    EXPECT_EQ(name, snap0.targets[1], static_cast<uint8_t>(3U));
    EXPECT_EQ(name, snap0.currentTarget, static_cast<uint8_t>(1U));

    uint32_t t = 0U;
    crossSingleMarker(dc, t); // Stop 1: Table 1
    EXPECT_EQ(name, dc.getState(), RobotState::ARRIVED);
    completeStopViaTrayLift(dc, t);
    EXPECT_EQ(name, dc.getState(), RobotState::DELIVERING);
    EXPECT_EQ(name, dc.getTelemetry().currentTarget, static_cast<uint8_t>(3U));

    crossSingleMarker(dc, t); // Pass Table 2
    EXPECT_EQ(name, dc.getState(), RobotState::DELIVERING);
    EXPECT_EQ(name, dc.getTelemetry().markersCrossed, static_cast<uint8_t>(2U));

    crossSingleMarker(dc, t); // Stop 2: Table 3
    EXPECT_EQ(name, dc.getState(), RobotState::ARRIVED);
    completeStopViaTrayLift(dc, t);
    EXPECT_EQ(name, dc.getState(), RobotState::RETURNING);
    EXPECT_EQ(name, dc.getTelemetry().returnMarkersRemaining, static_cast<uint8_t>(3U));

    completeTurnaround(dc, t);
    crossSingleMarker(dc, t); // T2
    crossSingleMarker(dc, t); // T1
    crossSingleMarker(dc, t); // Kitchen
    EXPECT_EQ(name, dc.getState(), RobotState::IDLE);
    EXPECT_TRUE(name, dc.getTelemetry().lastTripTimeMs > 0U);
}

// T12: Stop-1 sitting-on-marker departure guard ([1, 2])
void test_T12_two_order_stop1_departure_guard() {
    const char* name = "T12_two_order_stop1_departure_guard";
    DeliveryController dc;
    EXPECT_EQ(name, dc.startTwoOrder(1U, 2U, 0U), CommandResult::OK);

    uint32_t t = 0U;
    crossSingleMarker(dc, t); // Arrive at Table 1
    EXPECT_EQ(name, dc.getState(), RobotState::ARRIVED);

    completeStopViaTrayLift(dc, t, true); // Resume DELIVERING while bothBlack == true
    EXPECT_EQ(name, dc.getState(), RobotState::DELIVERING);
    EXPECT_EQ(name, dc.getTelemetry().markersCrossed, static_cast<uint8_t>(1U));

    // Staying on Table 1's marker for 600 ms must NOT double-count Table 1
    for (int i = 0; i < 6; ++i) {
        t += 100U;
        dc.update(makeInputs(t, true, true));
        EXPECT_EQ(name, dc.getState(), RobotState::DELIVERING);
        EXPECT_EQ(name, dc.getTelemetry().markersCrossed, static_cast<uint8_t>(1U));
    }

    // Leave T1 and reach T2
    crossSingleMarker(dc, t);
    EXPECT_EQ(name, dc.getTelemetry().markersCrossed, static_cast<uint8_t>(2U));
    EXPECT_EQ(name, dc.getState(), RobotState::ARRIVED);
}

// T13: Two-order pair [2, 3]
void test_T13_two_order_2_3() {
    const char* name = "T13_two_order_2_3";
    DeliveryController dc;
    EXPECT_EQ(name, dc.startTwoOrder(2U, 3U, 0U), CommandResult::OK);

    uint32_t t = 0U;
    crossSingleMarker(dc, t); // Pass T1
    EXPECT_EQ(name, dc.getState(), RobotState::DELIVERING);
    crossSingleMarker(dc, t); // Arrive T2
    EXPECT_EQ(name, dc.getState(), RobotState::ARRIVED);
    completeStopViaTrayLift(dc, t);
    EXPECT_EQ(name, dc.getState(), RobotState::DELIVERING);
    EXPECT_EQ(name, dc.getTelemetry().currentTarget, static_cast<uint8_t>(3U));

    crossSingleMarker(dc, t); // Arrive T3
    EXPECT_EQ(name, dc.getState(), RobotState::ARRIVED);
    completeStopViaTrayLift(dc, t);
    EXPECT_EQ(name, dc.getState(), RobotState::RETURNING);
    EXPECT_EQ(name, dc.getTelemetry().returnMarkersRemaining, static_cast<uint8_t>(3U));

    completeTurnaround(dc, t);
    crossSingleMarker(dc, t); // T2
    crossSingleMarker(dc, t); // T1
    crossSingleMarker(dc, t); // K
    EXPECT_EQ(name, dc.getState(), RobotState::IDLE);
}

// T14: TURN_MIN_MS = 600 guard and turnaround exit marker guard
void test_T14_turnaround_min_time_and_exit_guard() {
    const char* name = "T14_turnaround_min_time_and_exit_guard";
    DeliveryController dc;
    EXPECT_EQ(name, dc.startSingleOrder(2U, 0U), CommandResult::OK);

    uint32_t t = 0U;
    crossSingleMarker(dc, t); // T1
    crossSingleMarker(dc, t); // T2 -> ARRIVED
    completeStopViaTrayLift(dc, t);
    EXPECT_EQ(name, dc.getState(), RobotState::RETURNING);
    EXPECT_TRUE(name, dc.isTurningAround());

    // Line seen at 300 ms into turn must NOT exit turningAround
    t += 300U;
    const RobotOutputs outEarly = dc.update(makeInputs(t, true, true));
    EXPECT_TRUE(name, dc.isTurningAround());
    EXPECT_EQ(name, outEarly.leftMotor, static_cast<int16_t>(-dc.getConfig().pivotSpeed));
    EXPECT_EQ(name, outEarly.rightMotor, dc.getConfig().pivotSpeed);

    // Line seen at 600 ms exits turningAround and steers without counting current table marker
    t += 300U;
    const RobotOutputs outExit = dc.update(makeInputs(t, true, true));
    EXPECT_FALSE(name, dc.isTurningAround());
    EXPECT_EQ(name, outExit.leftMotor, dc.getConfig().baseSpeed);
    EXPECT_EQ(name, outExit.rightMotor, dc.getConfig().baseSpeed);
    EXPECT_EQ(name, dc.getTelemetry().returnMarkersRemaining, static_cast<uint8_t>(2U));

    // Holding bothBlack right after turnaround exit must still NOT decrement
    t += 100U;
    dc.update(makeInputs(t, true, true));
    EXPECT_EQ(name, dc.getTelemetry().returnMarkersRemaining, static_cast<uint8_t>(2U));
}

// T15: Turnaround line-loss immunity & TURN_TIMEOUT_MS = 4500
void test_T15_turnaround_line_loss_immunity_and_timeout() {
    const char* name = "T15_turnaround_line_loss_immunity_and_timeout";
    DeliveryController dc;
    EXPECT_EQ(name, dc.startSingleOrder(1U, 0U), CommandResult::OK);

    uint32_t t = 0U;
    crossSingleMarker(dc, t); // T1
    completeStopViaTrayLift(dc, t);
    EXPECT_EQ(name, dc.getState(), RobotState::RETURNING);
    EXPECT_TRUE(name, dc.isTurningAround());

    // Off-line for 1500 ms during turnaround does NOT trip FAILSAFE
    t += 1500U;
    dc.update(makeInputs(t, false, false));
    EXPECT_EQ(name, dc.getState(), RobotState::RETURNING);
    EXPECT_TRUE(name, dc.isTurningAround());
    EXPECT_EQ(name, dc.getTelemetry().timers.lineLossMs, 0U);

    // Reach 4499 ms -> still turning
    t += 2999U;
    dc.update(makeInputs(t, false, false));
    EXPECT_EQ(name, dc.getState(), RobotState::RETURNING);

    // Reach 4500 ms without reacquiring line -> FAILSAFE
    t += 1U;
    const RobotOutputs outFail = dc.update(makeInputs(t, false, false));
    EXPECT_EQ(name, dc.getState(), RobotState::FAILSAFE);
    EXPECT_EQ(name, outFail.leftMotor, static_cast<int16_t>(0));
    EXPECT_EQ(name, outFail.rightMotor, static_cast<int16_t>(0));
    EXPECT_EQ(name, outFail.buzzerMode, BuzzerMode::FAILSAFE_ALERT);
    EXPECT_EQ(name, outFail.ledMode, LedMode::FAST_BLINK_ALERT);
    EXPECT_TRUE(name, std::strlen(dc.getTelemetry().failsafeReason) > 0U);
}

// T16: ARRIVED dwell (500 ms) & ARRIVED_CHIME even if trayReleased == true
void test_T16_arrived_dwell_and_chime() {
    const char* name = "T16_arrived_dwell_and_chime";
    DeliveryController dc;
    EXPECT_EQ(name, dc.startSingleOrder(1U, 0U), CommandResult::OK);

    uint32_t t = 0U;
    crossSingleMarker(dc, t);
    EXPECT_EQ(name, dc.getState(), RobotState::ARRIVED);

    t += 499U;
    const RobotOutputs outWait = dc.update(makeInputs(t, true, true, 120.0f, true));
    EXPECT_EQ(name, dc.getState(), RobotState::ARRIVED);
    EXPECT_EQ(name, outWait.leftMotor, static_cast<int16_t>(0));
    EXPECT_EQ(name, outWait.rightMotor, static_cast<int16_t>(0));
    EXPECT_EQ(name, outWait.buzzerMode, BuzzerMode::ARRIVED_CHIME);
    EXPECT_EQ(name, outWait.ledMode, LedMode::DOUBLE_BLINK_WAIT);

    // At 500 ms transitions to WAITING_FOR_PICKUP and does NOT skip it on the same tick
    t += 1U;
    const RobotOutputs outNext = dc.update(makeInputs(t, true, true, 120.0f, true));
    EXPECT_EQ(name, dc.getState(), RobotState::WAITING_FOR_PICKUP);
    EXPECT_EQ(name, outNext.buzzerMode, BuzzerMode::NONE);
    EXPECT_EQ(name, dc.getTelemetry().timers.pickupRemainingMs, 20000U);
}

// T17: Tray lift (trayReleased = true) completes WAITING_FOR_PICKUP early
void test_T17_pickup_via_tray_lift() {
    const char* name = "T17_pickup_via_tray_lift";
    DeliveryController dc;
    EXPECT_EQ(name, dc.startSingleOrder(1U, 0U), CommandResult::OK);

    uint32_t t = 0U;
    crossSingleMarker(dc, t);
    t += 500U;
    dc.update(makeInputs(t, true, true, 120.0f, false));
    EXPECT_EQ(name, dc.getState(), RobotState::WAITING_FOR_PICKUP);

    t += 5000U;
    dc.update(makeInputs(t, true, true, 120.0f, false));
    EXPECT_EQ(name, dc.getState(), RobotState::WAITING_FOR_PICKUP);
    EXPECT_EQ(name, dc.getTelemetry().timers.pickupRemainingMs, 15000U);

    t += 100U;
    dc.update(makeInputs(t, true, true, 120.0f, true));
    EXPECT_EQ(name, dc.getState(), RobotState::RETURNING);
    EXPECT_EQ(name, dc.getTelemetry().timers.pickupRemainingMs, 0U);
}

// T18: 20000 ms pickup timeout
void test_T18_pickup_timeout_20s() {
    const char* name = "T18_pickup_timeout_20s";
    DeliveryController dc;
    EXPECT_EQ(name, dc.startSingleOrder(1U, 0U), CommandResult::OK);

    uint32_t t = 0U;
    crossSingleMarker(dc, t);
    t += 500U;
    dc.update(makeInputs(t, true, true, 120.0f, false));
    EXPECT_EQ(name, dc.getState(), RobotState::WAITING_FOR_PICKUP);
    EXPECT_EQ(name, dc.getTelemetry().timers.pickupRemainingMs, 20000U);

    t += 10000U;
    dc.update(makeInputs(t, true, true, 120.0f, false));
    EXPECT_EQ(name, dc.getState(), RobotState::WAITING_FOR_PICKUP);
    EXPECT_EQ(name, dc.getTelemetry().timers.pickupRemainingMs, 10000U);

    t += 9999U;
    dc.update(makeInputs(t, true, true, 120.0f, false));
    EXPECT_EQ(name, dc.getState(), RobotState::WAITING_FOR_PICKUP);
    EXPECT_EQ(name, dc.getTelemetry().timers.pickupRemainingMs, 1U);

    t += 1U;
    dc.update(makeInputs(t, true, true, 120.0f, false));
    EXPECT_EQ(name, dc.getState(), RobotState::RETURNING);
    EXPECT_EQ(name, dc.getTelemetry().timers.pickupRemainingMs, 0U);
}

// T19: Obstacle trigger < 20.0 cm & boundary 20.0 / <= 0 / >= 400 / NaN
void test_T19_obstacle_threshold_and_boundaries() {
    const char* name = "T19_obstacle_threshold_and_boundaries";
    DeliveryController dc;
    EXPECT_EQ(name, dc.startSingleOrder(1U, 0U), CommandResult::OK);

    dc.update(makeInputs(50U, true, false, 20.0f));
    EXPECT_EQ(name, dc.getState(), RobotState::DELIVERING);

    dc.update(makeInputs(100U, true, false, 0.0f));
    EXPECT_EQ(name, dc.getState(), RobotState::DELIVERING);

    dc.update(makeInputs(150U, true, false, -1.0f));
    EXPECT_EQ(name, dc.getState(), RobotState::DELIVERING);

    dc.update(makeInputs(200U, true, false, 400.0f));
    EXPECT_EQ(name, dc.getState(), RobotState::DELIVERING);

    dc.update(makeInputs(250U, true, false, std::numeric_limits<float>::quiet_NaN()));
    EXPECT_EQ(name, dc.getState(), RobotState::DELIVERING);

    const RobotOutputs outBlocked = dc.update(makeInputs(300U, true, false, 19.9f));
    EXPECT_EQ(name, dc.getState(), RobotState::BLOCKED);
    EXPECT_EQ(name, outBlocked.leftMotor, static_cast<int16_t>(0));
    EXPECT_EQ(name, outBlocked.rightMotor, static_cast<int16_t>(0));
    EXPECT_EQ(name, outBlocked.ledMode, LedMode::DOUBLE_BLINK_WAIT);
}

// T20: 5000 ms wait & repeating EXCUSE_ME beep cycle
void test_T20_blocked_5s_wait_and_excuse_me_beep() {
    const char* name = "T20_blocked_5s_wait_and_excuse_me_beep";
    DeliveryController dc;
    EXPECT_EQ(name, dc.startSingleOrder(1U, 0U), CommandResult::OK);

    dc.update(makeInputs(100U, true, false, 10.0f)); // Enter BLOCKED at t=100
    EXPECT_EQ(name, dc.getState(), RobotState::BLOCKED);
    EXPECT_EQ(name, dc.getTelemetry().blockedBeepCount, 0U);

    const RobotOutputs out4999 = dc.update(makeInputs(5099U, true, false, 10.0f));
    EXPECT_EQ(name, dc.getTelemetry().timers.blockedMs, 4999U);
    EXPECT_EQ(name, dc.getTelemetry().blockedBeepCount, 0U);
    EXPECT_EQ(name, out4999.buzzerMode, BuzzerMode::NONE);

    const RobotOutputs out5000 = dc.update(makeInputs(5100U, true, false, 10.0f));
    EXPECT_EQ(name, dc.getTelemetry().timers.blockedMs, 5000U);
    EXPECT_EQ(name, dc.getTelemetry().blockedBeepCount, 1U);
    EXPECT_EQ(name, out5000.buzzerMode, BuzzerMode::EXCUSE_ME);

    const RobotOutputs out5499 = dc.update(makeInputs(5599U, true, false, 10.0f));
    EXPECT_EQ(name, out5499.buzzerMode, BuzzerMode::EXCUSE_ME);

    const RobotOutputs out5500 = dc.update(makeInputs(5600U, true, false, 10.0f));
    EXPECT_EQ(name, out5500.buzzerMode, BuzzerMode::NONE);

    const RobotOutputs out10000 = dc.update(makeInputs(10100U, true, false, 10.0f));
    EXPECT_EQ(name, dc.getTelemetry().timers.blockedMs, 10000U);
    EXPECT_EQ(name, dc.getTelemetry().blockedBeepCount, 2U);
    EXPECT_EQ(name, out10000.buzzerMode, BuzzerMode::EXCUSE_ME);
}

// T21: Resume DELIVERING & RETURNING (mid-turn & post-turn)
void test_T21_blocked_resume_delivering_and_returning() {
    const char* name = "T21_blocked_resume_delivering_and_returning";
    DeliveryController dc;
    EXPECT_EQ(name, dc.startSingleOrder(1U, 0U), CommandResult::OK);

    // Block in DELIVERING then clear
    dc.update(makeInputs(100U, true, false, 12.0f));
    EXPECT_EQ(name, dc.getState(), RobotState::BLOCKED);
    dc.update(makeInputs(500U, true, false, 12.0f));
    const RobotOutputs outResumedDel = dc.update(makeInputs(550U, true, false, 20.0f));
    EXPECT_EQ(name, dc.getState(), RobotState::DELIVERING);
    EXPECT_EQ(name, dc.getTelemetry().timers.blockedMs, 0U);
    EXPECT_EQ(name, outResumedDel.leftMotor, dc.getConfig().steerSlowSpeed);
    EXPECT_EQ(name, outResumedDel.rightMotor, dc.getConfig().steerFastSpeed);

    // Advance to RETURNING (turningAround)
    uint32_t t = 550U;
    crossSingleMarker(dc, t);
    completeStopViaTrayLift(dc, t);
    EXPECT_EQ(name, dc.getState(), RobotState::RETURNING);
    EXPECT_TRUE(name, dc.isTurningAround());

    t += 300U;
    dc.update(makeInputs(t, false, false, 120.0f));
    EXPECT_EQ(name, dc.getTurnElapsedMs(), 300U);

    // Obstacle mid-turn freezes turnElapsedMs
    t += 50U;
    dc.update(makeInputs(t, false, false, 15.0f));
    EXPECT_EQ(name, dc.getState(), RobotState::BLOCKED);
    EXPECT_EQ(name, dc.getTurnElapsedMs(), 300U);

    t += 2000U;
    dc.update(makeInputs(t, false, false, 15.0f));
    EXPECT_EQ(name, dc.getTurnElapsedMs(), 300U);

    // Clear with 0.0 (out of range) -> resumes mid-turn immediately
    t += 100U;
    const RobotOutputs outTurnResume = dc.update(makeInputs(t, false, false, 0.0f));
    EXPECT_EQ(name, dc.getState(), RobotState::RETURNING);
    EXPECT_TRUE(name, dc.isTurningAround());
    EXPECT_EQ(name, dc.getTurnElapsedMs(), 400U);
    EXPECT_EQ(name, outTurnResume.leftMotor, static_cast<int16_t>(-dc.getConfig().pivotSpeed));
    EXPECT_EQ(name, outTurnResume.rightMotor, dc.getConfig().pivotSpeed);

    // Finish turn, then block & resume in FOLLOWING_HOME
    t += 200U;
    dc.update(makeInputs(t, true, true, 120.0f));
    EXPECT_FALSE(name, dc.isTurningAround());

    t += 100U;
    dc.update(makeInputs(t, true, false, 10.0f));
    EXPECT_EQ(name, dc.getState(), RobotState::BLOCKED);
    t += 100U;
    dc.update(makeInputs(t, true, false, 30.0f));
    EXPECT_EQ(name, dc.getState(), RobotState::RETURNING);
    EXPECT_FALSE(name, dc.isTurningAround());
}

// T22: Obstacle ignored during ARRIVED, WAITING_FOR_PICKUP, IDLE, FAILSAFE
void test_T22_obstacle_ignored_in_non_motion_states() {
    const char* name = "T22_obstacle_ignored_in_non_motion_states";
    DeliveryController dc;

    // IDLE
    dc.update(makeInputs(50U, false, false, 5.0f));
    EXPECT_EQ(name, dc.getState(), RobotState::IDLE);

    // ARRIVED & WAITING_FOR_PICKUP
    EXPECT_EQ(name, dc.startSingleOrder(1U, 100U), CommandResult::OK);
    uint32_t t = 100U;
    crossSingleMarker(dc, t);
    EXPECT_EQ(name, dc.getState(), RobotState::ARRIVED);

    t += 100U;
    dc.update(makeInputs(t, true, true, 5.0f, false));
    EXPECT_EQ(name, dc.getState(), RobotState::ARRIVED);

    t += 400U;
    dc.update(makeInputs(t, true, true, 5.0f, false));
    EXPECT_EQ(name, dc.getState(), RobotState::WAITING_FOR_PICKUP);

    t += 200U;
    dc.update(makeInputs(t, true, true, 5.0f, false));
    EXPECT_EQ(name, dc.getState(), RobotState::WAITING_FOR_PICKUP);

    // FAILSAFE ignores obstacle
    dc.reset(t);
    EXPECT_EQ(name, dc.startSingleOrder(1U, t), CommandResult::OK);
    t += 1001U;
    dc.update(makeInputs(t, false, false, 120.0f));
    EXPECT_EQ(name, dc.getState(), RobotState::FAILSAFE);
    t += 100U;
    dc.update(makeInputs(t, false, false, 5.0f));
    EXPECT_EQ(name, dc.getState(), RobotState::FAILSAFE);
}

// T23: Line-loss > 1000 ms boundary & reset on seeing black
void test_T23_line_loss_1000ms_boundary_and_reset() {
    const char* name = "T23_line_loss_1000ms_boundary_and_reset";
    DeliveryController dc;
    EXPECT_EQ(name, dc.startSingleOrder(1U, 0U), CommandResult::OK);

    // 999 ms off-line -> black resets to 0
    dc.update(makeInputs(999U, false, false));
    EXPECT_EQ(name, dc.getState(), RobotState::DELIVERING);
    EXPECT_EQ(name, dc.getTelemetry().timers.lineLossMs, 999U);

    dc.update(makeInputs(1050U, true, false));
    EXPECT_EQ(name, dc.getTelemetry().timers.lineLossMs, 0U);

    // Exact 1000 ms off-line -> still DELIVERING
    dc.update(makeInputs(2050U, false, false));
    EXPECT_EQ(name, dc.getState(), RobotState::DELIVERING);
    EXPECT_EQ(name, dc.getTelemetry().timers.lineLossMs, 1000U);

    // 1001 ms -> FAILSAFE
    const RobotOutputs outFail = dc.update(makeInputs(2051U, false, false));
    EXPECT_EQ(name, dc.getState(), RobotState::FAILSAFE);
    EXPECT_EQ(name, outFail.leftMotor, static_cast<int16_t>(0));
    EXPECT_EQ(name, outFail.rightMotor, static_cast<int16_t>(0));
    EXPECT_EQ(name, outFail.buzzerMode, BuzzerMode::FAILSAFE_ALERT);
    EXPECT_EQ(name, outFail.ledMode, LedMode::FAST_BLINK_ALERT);
    EXPECT_TRUE(name, std::strlen(dc.getTelemetry().failsafeReason) > 0U);
}

// T24: Line-loss frozen during BLOCKED & ignored in ARRIVED / WAITING_FOR_PICKUP
void test_T24_line_loss_frozen_in_blocked_and_ignored_at_table() {
    const char* name = "T24_line_loss_frozen_in_blocked_and_ignored_at_table";
    DeliveryController dc;
    EXPECT_EQ(name, dc.startSingleOrder(1U, 0U), CommandResult::OK);

    // Accumulate 800 ms line loss
    dc.update(makeInputs(800U, false, false, 120.0f));
    EXPECT_EQ(name, dc.getState(), RobotState::DELIVERING);
    EXPECT_EQ(name, dc.getTelemetry().timers.lineLossMs, 800U);

    // Enter BLOCKED and stay off-line for 5000 ms -> lineLossMs stays 800 ms
    dc.update(makeInputs(900U, false, false, 10.0f));
    EXPECT_EQ(name, dc.getState(), RobotState::BLOCKED);
    EXPECT_EQ(name, dc.getTelemetry().timers.lineLossMs, 800U);

    dc.update(makeInputs(5900U, false, false, 10.0f));
    EXPECT_EQ(name, dc.getState(), RobotState::BLOCKED);
    EXPECT_EQ(name, dc.getTelemetry().timers.lineLossMs, 800U);

    // Resume on small tick (+1 ms -> 801 ms), still DELIVERING, then +200 ms -> 1001 ms -> FAILSAFE
    dc.update(makeInputs(5901U, false, false, 120.0f));
    EXPECT_EQ(name, dc.getState(), RobotState::DELIVERING);
    EXPECT_EQ(name, dc.getTelemetry().timers.lineLossMs, 801U);

    dc.update(makeInputs(6101U, false, false, 120.0f));
    EXPECT_EQ(name, dc.getState(), RobotState::FAILSAFE);

    // Verify line-loss is ignored during ARRIVED / WAITING_FOR_PICKUP even if sensors read white
    dc.reset(7000U);
    EXPECT_EQ(name, dc.startSingleOrder(1U, 7000U), CommandResult::OK);
    uint32_t t = 7000U;
    crossSingleMarker(dc, t);
    EXPECT_EQ(name, dc.getState(), RobotState::ARRIVED);

    t += 500U;
    dc.update(makeInputs(t, false, false, 120.0f, false));
    EXPECT_EQ(name, dc.getState(), RobotState::WAITING_FOR_PICKUP);

    t += 5000U;
    dc.update(makeInputs(t, false, false, 120.0f, false));
    EXPECT_EQ(name, dc.getState(), RobotState::WAITING_FOR_PICKUP);
    EXPECT_EQ(name, dc.getTelemetry().timers.lineLossMs, 0U);
}

// T25: FAILSAFE lockout & reset(nowMs) recovery from any state
void test_T25_failsafe_lockout_and_reset_recovery() {
    const char* name = "T25_failsafe_lockout_and_reset_recovery";
    DeliveryController dc;

    // From FAILSAFE
    EXPECT_EQ(name, dc.startSingleOrder(1U, 0U), CommandResult::OK);
    dc.update(makeInputs(1001U, false, false));
    EXPECT_EQ(name, dc.getState(), RobotState::FAILSAFE);
    EXPECT_EQ(name, dc.startSingleOrder(1U, 1002U), CommandResult::ERR_BUSY);
    EXPECT_EQ(name, dc.startTwoOrder(1U, 2U, 1002U), CommandResult::ERR_BUSY);

    dc.reset(1100U);
    const TelemetrySnapshot snapReset = dc.getTelemetry();
    EXPECT_EQ(name, snapReset.state, RobotState::IDLE);
    EXPECT_EQ(name, snapReset.mode, OrderMode::NONE);
    EXPECT_EQ(name, snapReset.targetCount, static_cast<uint8_t>(0U));
    EXPECT_EQ(name, snapReset.tripTimeMs, 0U);
    EXPECT_EQ(name, snapReset.timers.lineLossMs, 0U);
    EXPECT_EQ(name, snapReset.blockedBeepCount, 0U);
    EXPECT_STREQ(name, snapReset.failsafeReason, "");
    const RobotOutputs outIdle = dc.update(makeInputs(1150U, false, false));
    EXPECT_EQ(name, outIdle.leftMotor, static_cast<int16_t>(0));
    EXPECT_EQ(name, outIdle.rightMotor, static_cast<int16_t>(0));
    EXPECT_EQ(name, outIdle.buzzerMode, BuzzerMode::NONE);

    // From BLOCKED
    EXPECT_EQ(name, dc.startSingleOrder(1U, 1200U), CommandResult::OK);
    dc.update(makeInputs(1300U, true, false, 10.0f));
    EXPECT_EQ(name, dc.getState(), RobotState::BLOCKED);
    dc.reset(1400U);
    EXPECT_EQ(name, dc.getState(), RobotState::IDLE);

    // From WAITING_FOR_PICKUP
    EXPECT_EQ(name, dc.startSingleOrder(1U, 1500U), CommandResult::OK);
    uint32_t t = 1500U;
    crossSingleMarker(dc, t);
    t += 500U;
    dc.update(makeInputs(t, true, true, 120.0f, false));
    EXPECT_EQ(name, dc.getState(), RobotState::WAITING_FOR_PICKUP);
    dc.reset(t + 50U);
    EXPECT_EQ(name, dc.getState(), RobotState::IDLE);
}

// T26: tripTimeMs & lastTripTimeMs tracking (including BLOCKED, 2-order, FAILSAFE freeze, and uint32_t wrap)
void test_T26_trip_time_and_last_trip_time_tracking() {
    const char* name = "T26_trip_time_and_last_trip_time_tracking";
    DeliveryController dc;

    // Start near uint32_t rollover to verify wraparound safety as well
    const uint32_t startT = 0xFFFFFF00u;
    uint32_t t = startT;
    EXPECT_EQ(name, dc.startTwoOrder(1U, 2U, t), CommandResult::OK);

    // DELIVERING (+100 ms across rollover)
    t += 100U;
    dc.update(makeInputs(t, true, false));
    EXPECT_EQ(name, dc.getTelemetry().tripTimeMs, 100U);

    // BLOCKED (+500 ms)
    t += 100U;
    dc.update(makeInputs(t, true, false, 10.0f));
    t += 400U;
    dc.update(makeInputs(t, true, false, 10.0f));
    EXPECT_EQ(name, dc.getTelemetry().tripTimeMs, 600U);

    // Resume & reach T1
    t += 100U;
    dc.update(makeInputs(t, true, false, 120.0f));
    t += 500U;
    dc.update(makeInputs(t, true, true, 120.0f));
    EXPECT_EQ(name, dc.getState(), RobotState::ARRIVED);

    // ARRIVED (+500) & WAITING_FOR_PICKUP (+200)
    t += 500U;
    dc.update(makeInputs(t, true, true, 120.0f, false));
    t += 200U;
    dc.update(makeInputs(t, true, true, 120.0f, true));
    EXPECT_EQ(name, dc.getState(), RobotState::DELIVERING);
    EXPECT_EQ(name, dc.getTelemetry().tripTimeMs, t - startT);

    // T2
    crossSingleMarker(dc, t);
    completeStopViaTrayLift(dc, t);
    completeTurnaround(dc, t);
    crossSingleMarker(dc, t); // T1
    crossSingleMarker(dc, t); // Kitchen

    const uint32_t expectedTotal = t - startT;
    EXPECT_EQ(name, dc.getState(), RobotState::IDLE);
    EXPECT_EQ(name, dc.getTelemetry().tripTimeMs, 0U);
    EXPECT_EQ(name, dc.getTelemetry().lastTripTimeMs, expectedTotal);

    // Next trip enters FAILSAFE: tripTimeMs freezes
    t += 1000U;
    EXPECT_EQ(name, dc.startSingleOrder(1U, t), CommandResult::OK);
    t += 1001U;
    dc.update(makeInputs(t, false, false));
    EXPECT_EQ(name, dc.getState(), RobotState::FAILSAFE);
    EXPECT_EQ(name, dc.getTelemetry().tripTimeMs, 1001U);

    t += 5000U;
    dc.update(makeInputs(t, false, false));
    EXPECT_EQ(name, dc.getTelemetry().tripTimeMs, 1001U);
    EXPECT_EQ(name, dc.getTelemetry().lastTripTimeMs, expectedTotal);
}

// T27 (P3c): Turnaround asymmetric exit cooldown prevents premature self-marker count
void test_T27_turnaround_asymmetric_exit_cooldown() {
    const char* name = "T27_turnaround_asymmetric_exit_cooldown";
    DeliveryController dc;
    EXPECT_EQ(name, dc.startSingleOrder(1U, 0U), CommandResult::OK);

    uint32_t t = 0U;
    crossSingleMarker(dc, t); // Arrive at T1
    completeStopViaTrayLift(dc, t);
    EXPECT_EQ(name, dc.getState(), RobotState::RETURNING);
    EXPECT_TRUE(name, dc.isTurningAround());
    EXPECT_EQ(name, dc.getTelemetry().returnMarkersRemaining, static_cast<uint8_t>(1U));

    // Asymmetric single-sensor reacquisition at 600 ms
    t += 600U;
    const RobotOutputs outExit = dc.update(makeInputs(t, true, false));
    EXPECT_EQ(name, dc.getState(), RobotState::RETURNING);
    EXPECT_FALSE(name, dc.isTurningAround());
    EXPECT_EQ(name, outExit.leftMotor, dc.getConfig().steerSlowSpeed);
    EXPECT_EQ(name, outExit.rightMotor, dc.getConfig().steerFastSpeed);
    EXPECT_EQ(name, dc.getTelemetry().returnMarkersRemaining, static_cast<uint8_t>(1U));

    // 30 ms later, both sensors cross current table's cross-marker -> MUST NOT count
    t += 30U;
    dc.update(makeInputs(t, true, true));
    EXPECT_EQ(name, dc.getState(), RobotState::RETURNING);
    EXPECT_EQ(name, dc.getTelemetry().returnMarkersRemaining, static_cast<uint8_t>(1U));

    // Re-arm and hit bothBlack before 500 ms cooldown expires -> STILL MUST NOT count
    t += 70U; // +100 ms since turnaround exit
    dc.update(makeInputs(t, true, false));
    t += 300U; // +400 ms since turnaround exit (< 500 ms)
    dc.update(makeInputs(t, true, true));
    EXPECT_EQ(name, dc.getState(), RobotState::RETURNING);
    EXPECT_EQ(name, dc.getTelemetry().returnMarkersRemaining, static_cast<uint8_t>(1U));

    // Arm and cross Kitchen marker at >= 500 ms since turnaround exit -> counts & completes
    t += 50U; // +450 ms
    dc.update(makeInputs(t, true, false));
    t += 50U; // +500 ms
    const RobotOutputs outDone = dc.update(makeInputs(t, true, true));
    EXPECT_EQ(name, dc.getState(), RobotState::IDLE);
    EXPECT_EQ(name, dc.getTelemetry().returnMarkersRemaining, static_cast<uint8_t>(0U));
    EXPECT_EQ(name, outDone.buzzerMode, BuzzerMode::COMPLETE_CHIME);
}

// T28 (P3d): Pre-existing obstacle on WAITING_FOR_PICKUP exit enters BLOCKED immediately
void test_T28_pickup_exit_with_preexisting_obstacle() {
    const char* name = "T28_pickup_exit_with_preexisting_obstacle";
    DeliveryController dc;
    EXPECT_EQ(name, dc.startTwoOrder(1U, 2U, 0U), CommandResult::OK);

    // Part A: Stop 1 -> Stop 2 DELIVERING with obstacle < 20 cm already present
    uint32_t t = 0U;
    crossSingleMarker(dc, t); // Arrive at Table 1
    EXPECT_EQ(name, dc.getState(), RobotState::ARRIVED);

    t += 500U;
    dc.update(makeInputs(t, true, true, 120.0f, false));
    EXPECT_EQ(name, dc.getState(), RobotState::WAITING_FOR_PICKUP);

    t += 100U;
    const RobotOutputs outBlockedDel = dc.update(makeInputs(t, true, true, 10.0f, true));
    EXPECT_EQ(name, dc.getState(), RobotState::BLOCKED);
    EXPECT_EQ(name, outBlockedDel.leftMotor, static_cast<int16_t>(0));
    EXPECT_EQ(name, outBlockedDel.rightMotor, static_cast<int16_t>(0));
    EXPECT_EQ(name, outBlockedDel.ledMode, LedMode::DOUBLE_BLINK_WAIT);
    EXPECT_EQ(name, outBlockedDel.buzzerMode, BuzzerMode::NONE);
    EXPECT_EQ(name, dc.getTelemetry().currentTarget, static_cast<uint8_t>(2U));

    // Once obstacle clears, resumes DELIVERING toward Stop 2
    t += 100U;
    const RobotOutputs outResumeDel = dc.update(makeInputs(t, true, true, 120.0f, true));
    EXPECT_EQ(name, dc.getState(), RobotState::DELIVERING);
    EXPECT_EQ(name, outResumeDel.leftMotor, dc.getConfig().baseSpeed);
    EXPECT_EQ(name, outResumeDel.rightMotor, dc.getConfig().baseSpeed);
    EXPECT_EQ(name, dc.getTelemetry().currentTarget, static_cast<uint8_t>(2U));

    // Part B: Final stop -> RETURNING with obstacle < 20 cm already present
    crossSingleMarker(dc, t); // Arrive at Table 2
    EXPECT_EQ(name, dc.getState(), RobotState::ARRIVED);

    t += 500U;
    dc.update(makeInputs(t, true, true, 120.0f, false));
    EXPECT_EQ(name, dc.getState(), RobotState::WAITING_FOR_PICKUP);

    t += 100U;
    const RobotOutputs outBlockedRet = dc.update(makeInputs(t, true, true, 10.0f, true));
    EXPECT_EQ(name, dc.getState(), RobotState::BLOCKED);
    EXPECT_EQ(name, outBlockedRet.leftMotor, static_cast<int16_t>(0));
    EXPECT_EQ(name, outBlockedRet.rightMotor, static_cast<int16_t>(0));
    EXPECT_EQ(name, outBlockedRet.ledMode, LedMode::DOUBLE_BLINK_WAIT);
    EXPECT_EQ(name, outBlockedRet.buzzerMode, BuzzerMode::NONE);
    EXPECT_EQ(name, dc.getTelemetry().currentTarget, static_cast<uint8_t>(0U));
    EXPECT_EQ(name, dc.getTelemetry().returnMarkersRemaining, static_cast<uint8_t>(2U));
    EXPECT_EQ(name, dc.getTurnElapsedMs(), 0U);

    // Stay blocked -> turn timer remains 0
    t += 500U;
    dc.update(makeInputs(t, true, true, 10.0f, true));
    EXPECT_EQ(name, dc.getState(), RobotState::BLOCKED);
    EXPECT_EQ(name, dc.getTurnElapsedMs(), 0U);

    // Clear obstacle -> resumes RETURNING (TURNING_AROUND)
    t += 100U;
    const RobotOutputs outResumeRet = dc.update(makeInputs(t, false, false, 120.0f, true));
    EXPECT_EQ(name, dc.getState(), RobotState::RETURNING);
    EXPECT_TRUE(name, dc.isTurningAround());
    EXPECT_EQ(name, dc.getTurnElapsedMs(), 100U);
    EXPECT_EQ(name, outResumeRet.leftMotor, static_cast<int16_t>(-dc.getConfig().pivotSpeed));
    EXPECT_EQ(name, outResumeRet.rightMotor, dc.getConfig().pivotSpeed);
}

// T29 (P2e): O(1) BLOCKED beep math & phase-accurate EXCUSE_ME remainder on large dt
void test_T29_blocked_large_dt_beep_count_and_excuse_me_phase() {
    const char* name = "T29_blocked_large_dt_beep_count_and_excuse_me_phase";
    DeliveryController dc;
    EXPECT_EQ(name, dc.startSingleOrder(1U, 0U), CommandResult::OK);

    // Enter BLOCKED at t=100
    dc.update(makeInputs(100U, true, false, 10.0f));
    EXPECT_EQ(name, dc.getState(), RobotState::BLOCKED);

    // Single jump dt=15000 -> 3 rings, remainder=0 -> EXCUSE_ME active for 500 ms
    const RobotOutputs out15000 = dc.update(makeInputs(15100U, true, false, 10.0f));
    EXPECT_EQ(name, dc.getTelemetry().timers.blockedMs, 15000U);
    EXPECT_EQ(name, dc.getTelemetry().blockedBeepCount, 3U);
    EXPECT_EQ(name, out15000.buzzerMode, BuzzerMode::EXCUSE_ME);

    // At +499 ms (15499 ms blocked) -> still EXCUSE_ME; at +600 ms (15600 ms blocked) -> NONE
    const RobotOutputs out15499 = dc.update(makeInputs(15599U, true, false, 10.0f));
    EXPECT_EQ(name, out15499.buzzerMode, BuzzerMode::EXCUSE_ME);
    const RobotOutputs out15600 = dc.update(makeInputs(15700U, true, false, 10.0f));
    EXPECT_EQ(name, dc.getTelemetry().timers.blockedMs, 15600U);
    EXPECT_EQ(name, dc.getTelemetry().blockedBeepCount, 3U);
    EXPECT_EQ(name, out15600.buzzerMode, BuzzerMode::NONE);

    // Fresh BLOCKED with single huge jump dt=15600 -> 3 rings, remainder=600 >= 500 -> NONE immediately
    dc.reset(20000U);
    EXPECT_EQ(name, dc.startSingleOrder(1U, 20000U), CommandResult::OK);
    dc.update(makeInputs(20100U, true, false, 10.0f));
    const RobotOutputs outDirect15600 = dc.update(makeInputs(35700U, true, false, 10.0f));
    EXPECT_EQ(name, dc.getTelemetry().timers.blockedMs, 15600U);
    EXPECT_EQ(name, dc.getTelemetry().blockedBeepCount, 3U);
    EXPECT_EQ(name, outDirect15600.buzzerMode, BuzzerMode::NONE);
}

// T30 (P1c): Backward nowMs jitter leaves monotonic lastUpdateMs_ intact
void test_T30_backward_now_ms_preserves_monotonic_clock() {
    const char* name = "T30_backward_now_ms_preserves_monotonic_clock";
    DeliveryController dc;
    EXPECT_EQ(name, dc.startSingleOrder(1U, 1000U), CommandResult::OK);

    dc.update(makeInputs(1500U, false, false));
    EXPECT_EQ(name, dc.getTelemetry().timers.lineLossMs, 500U);
    EXPECT_EQ(name, dc.getTelemetry().tripTimeMs, 500U);

    // Stale backward timestamp (1200 < 1500) -> dt=0 AND lastUpdateMs_ stays 1500
    dc.update(makeInputs(1200U, false, false));
    EXPECT_EQ(name, dc.getTelemetry().timers.lineLossMs, 500U);
    EXPECT_EQ(name, dc.getTelemetry().tripTimeMs, 500U);

    // Next forward timestamp (1600) advances by 100 ms (NOT 400 ms)
    dc.update(makeInputs(1600U, false, false));
    EXPECT_EQ(name, dc.getTelemetry().timers.lineLossMs, 600U);
    EXPECT_EQ(name, dc.getTelemetry().tripTimeMs, 600U);
}

// T31 (P3e): reset(nowMs) clears lastSensors_ to defaults
void test_T31_reset_clears_last_sensors() {
    const char* name = "T31_reset_clears_last_sensors";
    DeliveryController dc;
    EXPECT_EQ(name, dc.startSingleOrder(1U, 0U), CommandResult::OK);

    dc.update(makeInputs(50U, true, true, 10.0f, true));
    EXPECT_EQ(name, dc.getState(), RobotState::BLOCKED);
    EXPECT_EQ(name, dc.getTelemetry().sensors.distanceCm, 10.0f);
    EXPECT_TRUE(name, dc.getTelemetry().sensors.trayReleased);
    EXPECT_TRUE(name, dc.getTelemetry().sensors.irLeftBlack);

    dc.reset(100U);
    const TelemetrySnapshot snap = dc.getTelemetry();
    EXPECT_EQ(name, snap.state, RobotState::IDLE);
    EXPECT_EQ(name, snap.sensors.nowMs, 0U);
    EXPECT_FALSE(name, snap.sensors.irLeftBlack);
    EXPECT_FALSE(name, snap.sensors.irRightBlack);
    EXPECT_EQ(name, snap.sensors.distanceCm, 120.0f);
    EXPECT_FALSE(name, snap.sensors.trayReleased);
}

} // namespace

#ifdef PIO_UNIT_TEST
void setUp() {}
void tearDown() {}
#endif

int main() {
    struct TestCase {
        const char* name;
        void (*fn)();
    };

    const TestCase tests[] = {
        {"T01", test_T01_initial_state_and_invalid_commands},
        {"T02", test_T02_left_steer},
        {"T03", test_T03_right_steer},
        {"T04", test_T04_both_black_and_coast},
        {"T05", test_T05_kitchen_departure_guard},
        {"T06", test_T06_wide_tape_single_count},
        {"T07", test_T07_marker_debounce_bounce_rejection},
        {"T08", test_T08_single_order_table_1},
        {"T09", test_T09_single_order_table_2},
        {"T10", test_T10_single_order_table_3},
        {"T11", test_T11_two_order_unsorted_3_1},
        {"T12", test_T12_two_order_stop1_departure_guard},
        {"T13", test_T13_two_order_2_3},
        {"T14", test_T14_turnaround_min_time_and_exit_guard},
        {"T15", test_T15_turnaround_line_loss_immunity_and_timeout},
        {"T16", test_T16_arrived_dwell_and_chime},
        {"T17", test_T17_pickup_via_tray_lift},
        {"T18", test_T18_pickup_timeout_20s},
        {"T19", test_T19_obstacle_threshold_and_boundaries},
        {"T20", test_T20_blocked_5s_wait_and_excuse_me_beep},
        {"T21", test_T21_blocked_resume_delivering_and_returning},
        {"T22", test_T22_obstacle_ignored_in_non_motion_states},
        {"T23", test_T23_line_loss_1000ms_boundary_and_reset},
        {"T24", test_T24_line_loss_frozen_in_blocked_and_ignored_at_table},
        {"T25", test_T25_failsafe_lockout_and_reset_recovery},
        {"T26", test_T26_trip_time_and_last_trip_time_tracking},
        {"T27", test_T27_turnaround_asymmetric_exit_cooldown},
        {"T28", test_T28_pickup_exit_with_preexisting_obstacle},
        {"T29", test_T29_blocked_large_dt_beep_count_and_excuse_me_phase},
        {"T30", test_T30_backward_now_ms_preserves_monotonic_clock},
        {"T31", test_T31_reset_clears_last_sensors},
    };

#ifdef PIO_UNIT_TEST
    UNITY_BEGIN();
    for (const auto& tc : tests) {
        UnityDefaultTestRun(tc.fn, tc.name, __LINE__);
    }
    return UNITY_END();
#else
    int passed = 0;
    for (const auto& tc : tests) {
        const int before = gFailures;
        tc.fn();
        if (gFailures == before) {
            ++passed;
        } else {
            std::cerr << "Test " << tc.name << " failed.\n";
        }
    }
    std::cout << "Passed " << passed << "/" << (sizeof(tests) / sizeof(tests[0])) << " tests.\n";
    return gFailures == 0 ? 0 : 1;
#endif
}
