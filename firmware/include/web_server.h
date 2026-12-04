#pragma once

#if __has_include("delivery_controller.h")
#include "delivery_controller.h"
#else
#include "../lib/robot_core/include/delivery_controller.h"
#endif

namespace robot_web {

void initWebServer(robot_core::DeliveryController& controller);
void handleWebServer();

} // namespace robot_web
