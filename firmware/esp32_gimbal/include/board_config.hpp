#pragma once

#include "gimbal.hpp"
#include "gimbal_limits.hpp"

namespace board {

// Generic ESP32 Dev Module with an external, auto-direction TTL servo interface.
constexpr int imuSda = 21;
constexpr int imuScl = 22;
constexpr std::uint8_t imuAddress = 0x68;

// I2C communication configuration
constexpr std::uint32_t imuClockHz = 100000;
constexpr std::uint16_t imuTimeoutMs = 2;

// Sensor identity configuration
constexpr std::uint8_t imuStandardIdentity = 0x68;
constexpr std::uint8_t imuAlternativeIdentity = 0x75;

// Explicit compatibility mode
constexpr bool imuAllowNonStandardIdentity = true;

// Keep disabled until physical sensor tests pass
constexpr bool imuCompatibilityValidated = true;

constexpr std::uint32_t servoBaud = 1000000;
constexpr std::uint32_t servoTimeoutUs = 3000;
constexpr int servoRx = 16;
constexpr int servoTx = 17;
constexpr int armButton = 27; // Active-low momentary switch to GND. Set to -1 for USB only.

// Each camera component selects a signed sensor axis (X = 1, Y = 2, Z = 3).
constexpr std::array<int, 3> imuToCamera{{1, 2, 3}};

// Software travel measured from each joint's configured encoder zero.
constexpr float travelLimitRad = 60.0f * gimbal::twoPi / 360.0f;

// Each row gives the servo ID, encoder zero and direction, travel bounds, and velocity PID gains.
// The outer roll axis comes first so its feedback and commands use index 0 throughout the firmware.
constexpr gimbal::Config control{
    {{
                                                        // Kp ;  Ki ;  Kd
        {2, 2048, -1, -travelLimitRad, travelLimitRad, {0.40f, 0.50f, 0.010f}}, // roll_joint, outer servo
        {1, 2048, -1, -travelLimitRad, travelLimitRad, {0.40f, 0.50f, 0.010f}}, // pitch_joint, IMU cradle servo
    }},
    true, // Set true after measuring and entering the assembled gimbal's travel and zero.
    0.35f, // Proportional camera angle correction, rad/rad
    0.06f, // Camera rate damping, seconds
    0.25f, // Initial servo speed and target slew cap, rad/s
};

// The generated limits come from the nominal URDF. Physical travel still needs bench verification.
constexpr bool withinModel(const gimbal::AxisConfig& axis, gimbal_model::Limits limits) {
  return axis.lowerRad >= limits.lower && axis.upperRad <= limits.upper &&
         control.maxSpeedRadPerSec <= limits.velocity;
}

static_assert(withinModel(control.axes[0], gimbal_model::roll_joint), "Roll travel or speed exceeds the URDF");
static_assert(withinModel(control.axes[1], gimbal_model::pitch_joint), "Pitch travel or speed exceeds the URDF");

// Raw STS acceleration setting written alongside each position target.
constexpr std::uint8_t servoAcceleration = 10;

}  // namespace board

// Board configuration supplies wiring, encoder calibration, and control gains.
// Read the roll and pitch travel limits from the generated model header
// FOR EACH configured servo
//   Require its travel and speed to fit within the model limits at compile time
