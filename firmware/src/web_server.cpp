#include "../include/web_server.h"
#include "../include/web_ui_generated.h"

#ifdef ARDUINO
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#endif

#include <cstdio>
#include <cstring>

namespace robot_web {

namespace {

robot_core::DeliveryController* gController = nullptr;

#ifdef ARDUINO
WebServer gServer(80);
#endif

String buildStatusJson(const robot_core::TelemetrySnapshot& snap) {
    char buf[512];
    int n = std::snprintf(
        buf,
        sizeof(buf),
        R"JSON({"state":"%s","mode":"%s","targets":[%u,%u],"targetCount":%u,"currentTargetIndex":%u,"currentTarget":%u,"markersCrossed":%u,"returnMarkersRemaining":%u,"tripTimeMs":%lu,"lastTripTimeMs":%lu,"sensors":{"irLeftBlack":%s,"irRightBlack":%s,"distanceCm":%.1f,"trayReleased":%s},"timers":{"blockedMs":%lu,"pickupRemainingMs":%lu,"lineLossMs":%lu},"blockedBeepCount":%lu,"failsafeReason":"%s"})JSON",
        robot_core::toString(snap.state),
        robot_core::toString(snap.mode),
        static_cast<unsigned>(snap.targets[0]),
        static_cast<unsigned>(snap.targets[1]),
        static_cast<unsigned>(snap.targetCount),
        static_cast<unsigned>(snap.currentTargetIndex),
        static_cast<unsigned>(snap.currentTarget),
        static_cast<unsigned>(snap.markersCrossed),
        static_cast<unsigned>(snap.returnMarkersRemaining),
        static_cast<unsigned long>(snap.tripTimeMs),
        static_cast<unsigned long>(snap.lastTripTimeMs),
        snap.sensors.irLeftBlack ? "true" : "false",
        snap.sensors.irRightBlack ? "true" : "false",
        static_cast<double>(snap.sensors.distanceCm),
        snap.sensors.trayReleased ? "true" : "false",
        static_cast<unsigned long>(snap.timers.blockedMs),
        static_cast<unsigned long>(snap.timers.pickupRemainingMs),
        static_cast<unsigned long>(snap.timers.lineLossMs),
        static_cast<unsigned long>(snap.blockedBeepCount),
        snap.failsafeReason ? snap.failsafeReason : ""
    );
    if (n < 0) {
        return String("{}");
    }
    return String(buf);
}

bool parseOrderJson(const String& body, bool& isTwoOrder, uint8_t& tableA, uint8_t& tableB) {
    if (body.length() == 0 || body.indexOf('{') < 0 || body.indexOf('}') < 0) {
        return false;
    }

    int modeIdx = body.indexOf(R"("mode")");
    if (modeIdx < 0) {
        return false;
    }

    bool hasSingle = body.indexOf(R"("single")", modeIdx) >= 0;
    bool hasTwo = body.indexOf(R"("two")", modeIdx) >= 0;
    if (hasSingle == hasTwo) {
        return false; // Neither or ambiguous mode
    }
    isTwoOrder = hasTwo;

    int tablesIdx = body.indexOf(R"("tables")");
    if (tablesIdx < 0) {
        return false;
    }
    int openBracket = body.indexOf('[', tablesIdx);
    int closeBracket = body.indexOf(']', openBracket);
    if (openBracket < 0 || closeBracket < 0) {
        return false;
    }

    String list = body.substring(openBracket + 1, closeBracket);
    list.trim();
    if (list.length() == 0) {
        return false;
    }

    int commaIdx = list.indexOf(',');
    if (!isTwoOrder) {
        if (commaIdx >= 0) {
            return false; // Single order must have exactly 1 table
        }
        long val = list.toInt();
        if (val < 1 || val > 3) {
            return false;
        }
        tableA = static_cast<uint8_t>(val);
        tableB = 0;
        return true;
    } else {
        if (commaIdx < 0 || list.indexOf(',', commaIdx + 1) >= 0) {
            return false; // Two-order must have exactly 2 tables
        }
        String first = list.substring(0, commaIdx);
        String second = list.substring(commaIdx + 1);
        first.trim();
        second.trim();
        long a = first.toInt();
        long b = second.toInt();
        if (a < 1 || a > 3 || b < 1 || b > 3 || a == b) {
            return false;
        }
        tableA = static_cast<uint8_t>(a);
        tableB = static_cast<uint8_t>(b);
        return true;
    }
}

#ifdef ARDUINO
void handleRoot() {
    gServer.send_P(200, "text/html", PHONE_UI_HTML);
}

void handleStatus() {
    if (!gController) {
        gServer.send(500, "application/json", "{\"error\":\"Controller not initialized\"}");
        return;
    }
    gServer.send(200, "application/json", buildStatusJson(gController->getTelemetry()));
}

void handleOrder() {
    if (!gController) {
        gServer.send(500, "application/json", "{\"error\":\"Controller not initialized\"}");
        return;
    }
    String body = gServer.arg("plain");
    bool isTwoOrder = false;
    uint8_t tableA = 0;
    uint8_t tableB = 0;
    if (!parseOrderJson(body, isTwoOrder, tableA, tableB)) {
        gServer.send(400, "application/json", "{\"error\":\"Malformed or invalid order payload\"}");
        return;
    }

    uint32_t nowMs = millis();
    robot_core::CommandResult res = isTwoOrder
        ? gController->startTwoOrder(tableA, tableB, nowMs)
        : gController->startSingleOrder(tableA, nowMs);

    if (res == robot_core::CommandResult::OK) {
        gServer.send(200, "application/json", buildStatusJson(gController->getTelemetry()));
    } else if (res == robot_core::CommandResult::ERR_BUSY) {
        gServer.send(409, "application/json", "{\"error\":\"Robot is busy\"}");
    } else {
        gServer.send(400, "application/json", "{\"error\":\"Invalid table selection\"}");
    }
}

void handleReset() {
    if (!gController) {
        gServer.send(500, "application/json", "{\"error\":\"Controller not initialized\"}");
        return;
    }
    gController->reset(millis());
    gServer.send(200, "application/json", buildStatusJson(gController->getTelemetry()));
}
#endif

} // namespace

void initWebServer(robot_core::DeliveryController& controller) {
    gController = &controller;
#ifdef ARDUINO
    gServer.on("/", HTTP_GET, handleRoot);
    gServer.on("/api/status", HTTP_GET, handleStatus);
    gServer.on("/api/order", HTTP_POST, handleOrder);
    gServer.on("/api/reset", HTTP_POST, handleReset);
    gServer.begin();
#endif
}

void handleWebServer() {
#ifdef ARDUINO
    gServer.handleClient();
#endif
}

} // namespace robot_web
