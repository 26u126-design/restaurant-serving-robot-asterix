#include <Arduino.h>
#include <WiFi.h>

#if __has_include("delivery_controller.h")
#include "delivery_controller.h"
#else
#include "../lib/robot_core/include/delivery_controller.h"
#endif
#include "../include/hal_esp32.h"
#include "../include/pins.h"
#include "../include/web_server.h"

namespace {

const char* kApSsid = "Restaurant_Robot_AP";
const char* kApPassword = "password123";

robot_core::RobotConfig makeRobotConfig() {
    robot_core::RobotConfig cfg{};
    cfg.markerDebounceMs   = MARKER_DEBOUNCE_MS;
    cfg.blockedWaitMs      = BLOCKED_WAIT_MS;
    cfg.pickupTimeoutMs    = PICKUP_TIMEOUT_MS;
    cfg.lineLossFailsafeMs = LINE_LOSS_FAILSAFE_MS;
    cfg.arrivedDwellMs     = ARRIVED_DWELL_MS;
    cfg.turnMinMs          = TURN_MIN_MS;
    cfg.turnTimeoutMs      = TURN_TIMEOUT_MS;
    cfg.obstacleThresholdCm = OBSTACLE_THRESHOLD_CM;
    return cfg;
}

robot_core::DeliveryController gController(makeRobotConfig());
uint32_t gLastControlStepMs = 0U;
constexpr uint32_t kControlIntervalMs = 20U;

} // namespace

void setup() {
    Serial.begin(115200);
    hal_esp32::initHardware();

    WiFi.mode(WIFI_AP);
    WiFi.softAP(kApSsid, kApPassword);
    Serial.print("AP IP address: ");
    Serial.println(WiFi.softAPIP());

    robot_web::initWebServer(gController);
    gLastControlStepMs = millis();
}

void loop() {
    robot_web::handleWebServer();

    uint32_t nowMs = millis();
    if ((nowMs - gLastControlStepMs) >= kControlIntervalMs) {
        gLastControlStepMs = nowMs;
        robot_core::SensorInputs inputs = hal_esp32::readSensors(nowMs);
        robot_core::RobotOutputs outputs = gController.update(inputs);
        hal_esp32::applyOutputs(outputs, nowMs);
    }
}
