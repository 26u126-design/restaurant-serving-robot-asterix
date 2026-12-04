#pragma once

#if __has_include("robot_types.h")
#include "robot_types.h"
#else
#include "../lib/robot_core/include/robot_types.h"
#endif
#include <cstdint>

namespace hal_esp32 {

void initHardware();
robot_core::SensorInputs readSensors(uint32_t nowMs);
void applyOutputs(const robot_core::RobotOutputs& outputs, uint32_t nowMs);
void setMotorCommand(int16_t leftSpeed, int16_t rightSpeed, uint32_t nowMs);

} // namespace hal_esp32
