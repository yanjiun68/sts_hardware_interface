#pragma once

#include "gimbal.hpp"
#include "gimbal_limits.hpp"

namespace board {

// Generic ESP32 Dev Module with an external, auto-direction TTL servo interface.
constexpr int imuSda = 21;
constexpr int imuScl = 22;
constexpr std::uint8_t imuAddress = 0x68;
constexpr int servoRx = 16;
constexpr int servoTx = 17;
constexpr int armButton = 27; // Active-low momentary switch to GND. Set to -1 for USB only.

// Each camera component selects a signed sensor axis (X = 1, Y = 2, Z = 3).
constexpr std::array<int, 3> imuToCamera{{1, 2, 3}};

constexpr gimbal::Config control{
    {{
        {2, 2048, -1, -0.20f, 0.20f, {0.40f, 0.50f, 0.010f}}, // roll_joint, outer servo
        {1, 2048, -1, -0.20f, 0.20f, {0.40f, 0.50f, 0.010f}}, // pitch_joint, IMU cradle servo
    }},
    false, // Set true after measuring and entering the assembled gimbal's travel and zero.
    0.35f, // Proportional camera angle correction, rad/rad
    0.06f, // Camera rate damping, seconds
    0.25f, // Initial servo speed and target slew cap, rad/s
};

constexpr bool withinModel(const gimbal::AxisConfig& axis, gimbal_model::Limits limits) {
  return axis.lowerRad >= limits.lower && axis.upperRad <= limits.upper &&
         control.maxSpeedRadPerSec <= limits.velocity;
}

static_assert(withinModel(control.axes[0], gimbal_model::roll_joint), "Roll travel or speed exceeds the URDF");
static_assert(withinModel(control.axes[1], gimbal_model::pitch_joint), "Pitch travel or speed exceeds the URDF");

constexpr std::uint8_t servoAcceleration = 10;

}  // namespace board
