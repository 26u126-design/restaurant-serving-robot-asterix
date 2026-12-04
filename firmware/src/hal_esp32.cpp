#include "../include/hal_esp32.h"
#include "../include/pins.h"

#ifdef ARDUINO
#include <Arduino.h>
#endif

namespace hal_esp32 {

namespace {

constexpr uint32_t kPwmFreqHz = 5000U;
constexpr uint8_t  kPwmResolutionBits = 8U;

#ifdef ARDUINO
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
inline void setupPwmPin(uint8_t pin, uint8_t /*channel*/) {
    ledcAttach(pin, kPwmFreqHz, kPwmResolutionBits);
}
inline void writePwmPin(uint8_t pin, uint8_t /*channel*/, uint8_t duty) {
    ledcWrite(pin, duty);
}
#else
inline void setupPwmPin(uint8_t pin, uint8_t channel) {
    ledcSetup(channel, kPwmFreqHz, kPwmResolutionBits);
    ledcAttachPin(pin, channel);
}
inline void writePwmPin(uint8_t /*pin*/, uint8_t channel, uint8_t duty) {
    ledcWrite(channel, duty);
}
#endif
#endif

struct MotorState {
    int8_t lastDir = 0;
    uint32_t coastUntilMs = 0U;
};

MotorState gLeftMotor{};
MotorState gRightMotor{};

// Ultrasonic non-blocking cache (>= 60ms ping interval)
uint32_t gLastPingMs = 0U;
float gLastDistanceCm = 120.0f;

// Tray switch 50ms debounce state
bool gTrayRawLast = false;
bool gTrayDebounced = false;
uint32_t gTrayChangeMs = 0U;

int16_t applyDeadbandFloor(int16_t speed) {
    if (speed == 0) {
        return 0;
    }
    int16_t mag = (speed < 0) ? static_cast<int16_t>(-speed) : speed;
    if (mag < MOTOR_MIN_PWM) {
        mag = MOTOR_MIN_PWM;
    }
    if (mag > 255) {
        mag = 255;
    }
    return (speed < 0) ? static_cast<int16_t>(-mag) : mag;
}

void driveChannel(
    uint8_t pinFwd,
    uint8_t chFwd,
    uint8_t pinRev,
    uint8_t chRev,
    int16_t speed,
    MotorState& state,
    uint32_t nowMs
) {
    int16_t shaped = applyDeadbandFloor(speed);
    int8_t desiredDir = (shaped > 0) ? 1 : ((shaped < 0) ? -1 : 0);

    // Coast-before-reverse protection to avoid shoot-through / current spikes
    if (desiredDir != 0 && state.lastDir != 0 && desiredDir != state.lastDir) {
        state.coastUntilMs = nowMs + MOTOR_COAST_REVERSE_MS;
        state.lastDir = 0;
    }

    if (static_cast<int32_t>(nowMs - state.coastUntilMs) < 0) {
#ifdef ARDUINO
        writePwmPin(pinFwd, chFwd, 0);
        writePwmPin(pinRev, chRev, 0);
#endif
        return;
    }

    state.lastDir = desiredDir;

#ifdef ARDUINO
    if (shaped > 0) {
        writePwmPin(pinFwd, chFwd, static_cast<uint8_t>(shaped));
        writePwmPin(pinRev, chRev, 0);
    } else if (shaped < 0) {
        writePwmPin(pinFwd, chFwd, 0);
        writePwmPin(pinRev, chRev, static_cast<uint8_t>(-shaped));
    } else {
        writePwmPin(pinFwd, chFwd, 0);
        writePwmPin(pinRev, chRev, 0);
    }
#else
    (void)pinFwd;
    (void)chFwd;
    (void)pinRev;
    (void)chRev;
#endif
}

float readUltrasonicThrottled(uint32_t nowMs) {
    if ((nowMs - gLastPingMs) < ULTRASONIC_PING_INTERVAL_MS) {
        return gLastDistanceCm;
    }
    gLastPingMs = nowMs;

#ifdef ARDUINO
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);

    // 25ms timeout (~4.2m); pulseIn == 0 means no echo / out of range
    unsigned long duration = pulseIn(ECHO_PIN, HIGH, 25000UL);
    if (duration == 0) {
        gLastDistanceCm = 400.0f;
    } else {
        gLastDistanceCm = (static_cast<float>(duration) * 0.0343f) * 0.5f;
    }
#endif
    return gLastDistanceCm;
}

bool readTrayDebounced(uint32_t nowMs) {
#ifdef ARDUINO
    bool rawReleased = (digitalRead(TRAY_SWITCH) == HIGH);
#else
    bool rawReleased = false;
#endif
    if (rawReleased != gTrayRawLast) {
        gTrayRawLast = rawReleased;
        gTrayChangeMs = nowMs;
    }
    if ((nowMs - gTrayChangeMs) >= TRAY_DEBOUNCE_MS) {
        gTrayDebounced = gTrayRawLast;
    }
    return gTrayDebounced;
}

void updateBuzzerNonBlocking(robot_core::BuzzerMode mode, uint32_t nowMs) {
    bool on = false;
    switch (mode) {
        case robot_core::BuzzerMode::NONE:
            on = false;
            break;
        case robot_core::BuzzerMode::EXCUSE_ME:
            on = ((nowMs % 400U) < 200U);
            break;
        case robot_core::BuzzerMode::ARRIVED_CHIME:
            on = ((nowMs % 300U) < 150U);
            break;
        case robot_core::BuzzerMode::COMPLETE_CHIME:
            on = ((nowMs % 250U) < 125U);
            break;
        case robot_core::BuzzerMode::FAILSAFE_ALERT:
            on = ((nowMs % 200U) < 100U);
            break;
    }
#ifdef ARDUINO
    digitalWrite(BUZZER, on ? HIGH : LOW);
#else
    (void)on;
#endif
}

void updateStatusLedNonBlocking(robot_core::LedMode mode, uint32_t nowMs) {
    bool on = false;
    switch (mode) {
        case robot_core::LedMode::SOLID_IDLE:
            on = true;
            break;
        case robot_core::LedMode::SLOW_BLINK_ACTIVE:
            on = ((nowMs % 1000U) < 500U);
            break;
        case robot_core::LedMode::DOUBLE_BLINK_WAIT: {
            uint32_t phase = nowMs % 1000U;
            on = (phase < 120U) || (phase >= 240U && phase < 360U);
            break;
        }
        case robot_core::LedMode::FAST_BLINK_ALERT:
            on = ((nowMs % 250U) < 125U);
            break;
    }
#ifdef ARDUINO
    digitalWrite(STATUS_LED, on ? HIGH : LOW);
#else
    (void)on;
#endif
}

} // namespace

void initHardware() {
#ifdef ARDUINO
    // GPIOs 34 and 35 are input-only on ESP32 (never INPUT_PULLUP)
    pinMode(IR_LEFT, INPUT);
    pinMode(IR_RIGHT, INPUT);

    pinMode(TRIG_PIN, OUTPUT);
    digitalWrite(TRIG_PIN, LOW);
    pinMode(ECHO_PIN, INPUT);

    pinMode(TRAY_SWITCH, INPUT_PULLUP);
    pinMode(BUZZER, OUTPUT);
    digitalWrite(BUZZER, LOW);
    pinMode(STATUS_LED, OUTPUT);
    digitalWrite(STATUS_LED, HIGH);

    setupPwmPin(PWMA1, 0);
    setupPwmPin(PWMA2, 1);
    setupPwmPin(PWMB1, 2);
    setupPwmPin(PWMB2, 3);
    writePwmPin(PWMA1, 0, 0);
    writePwmPin(PWMA2, 1, 0);
    writePwmPin(PWMB1, 2, 0);
    writePwmPin(PWMB2, 3, 0);
#endif
}

robot_core::SensorInputs readSensors(uint32_t nowMs) {
    robot_core::SensorInputs inputs{};
    inputs.nowMs = nowMs;
#ifdef ARDUINO
    inputs.irLeftBlack = (digitalRead(IR_LEFT) == IR_BLACK_LEVEL);
    inputs.irRightBlack = (digitalRead(IR_RIGHT) == IR_BLACK_LEVEL);
#endif
    inputs.distanceCm = readUltrasonicThrottled(nowMs);
    inputs.trayReleased = readTrayDebounced(nowMs);
    return inputs;
}

void setMotorCommand(int16_t leftSpeed, int16_t rightSpeed, uint32_t nowMs) {
    driveChannel(PWMA1, 0, PWMA2, 1, leftSpeed, gLeftMotor, nowMs);
    driveChannel(PWMB1, 2, PWMB2, 3, rightSpeed, gRightMotor, nowMs);
}

void applyOutputs(const robot_core::RobotOutputs& outputs, uint32_t nowMs) {
    setMotorCommand(outputs.leftMotor, outputs.rightMotor, nowMs);
    updateBuzzerNonBlocking(outputs.buzzerMode, nowMs);
    updateStatusLedNonBlocking(outputs.ledMode, nowMs);
}

} // namespace hal_esp32
