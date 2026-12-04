#pragma once

#include <cstdint>

// --- L9110S Motor Driver Pins (Reference GPIO Pinout) ---
constexpr uint8_t PWMA1 = 25; // Left motor forward
constexpr uint8_t PWMA2 = 26; // Left motor backward
constexpr uint8_t PWMB1 = 32; // Right motor forward
constexpr uint8_t PWMB2 = 33; // Right motor backward

// --- Sensors & Peripherals ---
// GPIOs 34 and 35 are input-only on ESP32 (no internal pull-up/pull-down)
constexpr uint8_t IR_LEFT     = 34; // Left IR line sensor
constexpr uint8_t IR_RIGHT    = 35; // Right IR line sensor
constexpr uint8_t TRIG_PIN    = 18; // HC-SR04 Trig
constexpr uint8_t ECHO_PIN    = 19; // HC-SR04 Echo (use 5V -> 3.3V resistor divider)
constexpr uint8_t TRAY_SWITCH = 23; // Push switch under tray (INPUT_PULLUP: LOW = loaded, HIGH = released)
constexpr uint8_t BUZZER      = 21; // Active buzzer output
constexpr uint8_t STATUS_LED  = 2;  // Onboard ESP32 status LED

// --- IR Sensor Polarity ---
// Set to LOW (0) if sensor outputs LOW on black tape, or HIGH (1) if inverted.
constexpr int IR_BLACK_LEVEL = 0;

// --- Core Timing & Distance Thresholds ---
constexpr uint32_t MARKER_DEBOUNCE_MS    = 500U;
constexpr float    OBSTACLE_THRESHOLD_CM = 20.0f;
constexpr uint32_t BLOCKED_WAIT_MS       = 5000U;
constexpr uint32_t PICKUP_TIMEOUT_MS     = 20000U;
constexpr uint32_t LINE_LOSS_FAILSAFE_MS = 1000U;
constexpr uint32_t ARRIVED_DWELL_MS      = 500U;
constexpr uint32_t TURN_MIN_MS           = 600U;
constexpr uint32_t TURN_TIMEOUT_MS       = 4500U;

// --- HAL Sensor & Actuator Tuning ---
constexpr uint32_t ULTRASONIC_PING_INTERVAL_MS = 60U;
constexpr uint32_t TRAY_DEBOUNCE_MS            = 50U;
constexpr int16_t  MOTOR_MIN_PWM               = 90;  // Deadband floor for BO motors
constexpr uint32_t MOTOR_COAST_REVERSE_MS      = 25U; // Coast-before-reverse protection
