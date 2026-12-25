#pragma once

// =============================================================================
// board_config.hpp
// Purpose: Hardware pinout, bus timings, IMU identity policy, mounting frame,
//          servo IDs/calibration, travel bounds, and control gains for ESP32.
// Notes:   Compile-time static_asserts enforce URDF limits from gimbal_limits.hpp.
// =============================================================================

#include "gimbal.hpp"
#include "gimbal_limits.hpp"

namespace board {

// --- I2C / IMU Configuration (MPU6050) ---
// Generic ESP32 Dev Module with an external, auto-direction TTL servo interface.
constexpr int imuSda = 21;
constexpr int imuScl = 22;
constexpr std::uint8_t imuAddress = 0x68;

// I2C communication configuration
constexpr std::uint32_t imuClockHz = 100000;
constexpr std::uint16_t imuTimeoutMs = 2;

// Sensor identity configuration (WHO_AM_I register 0x75 values)
constexpr std::uint8_t imuStandardIdentity = 0x68;
constexpr std::uint8_t imuAlternativeIdentity = 0x75;

// Explicit compatibility mode — DBG: verify raw_id via `diag imu` or `imu_test`
constexpr bool imuAllowNonStandardIdentity = true;

// Keep disabled until physical sensor tests pass
constexpr bool imuCompatibilityValidated = true;

// --- UART / Servo Bus & Local UI ---
constexpr std::uint32_t servoBaud = 1000000;
constexpr std::uint32_t servoTimeoutUs = 3000; // DBG: Tune if `diag bus` shows frequent timeout/partial_response.
constexpr int servoRx = 16;
constexpr int servoTx = 17;
constexpr int armButton = 27; // Active-low momentary switch to GND. Set to -1 for USB only.

// --- Coordinate Frame & Joint Calibration ---
// Each camera component selects a signed sensor axis (X = 1, Y = 2, Z = 3).
constexpr std::array<int, 3> imuToCamera{{1, 2, 3}};

// Software travel measured from each joint's configured encoder zero.
constexpr float travelLimitRad = 60.0f * gimbal::twoPi / 360.0f;

// Each row gives the servo ID, encoder zero and direction, travel bounds, and velocity PID gains.
// The outer roll axis comes first so its feedback and commands use index 0 throughout the firmware.
constexpr gimbal::Config control{
    {{
                                                        // Kp ;  Ki ;  Kd
        {2, 2048, -1, -travelLimitRad, travelLimitRad, {51.4692f, 788.8046f, 0.7468f}}, // roll_joint, outer servo
        {1, 2048, -1, -travelLimitRad, travelLimitRad, {51.4692f, 788.8046f, 0.7468f}}, // pitch_joint, IMU cradle servo
    }},
    true, // Set true after measuring and entering the assembled gimbal's travel and zero.
    0.65f, // Proportional camera angle correction, rad/rad
    0.15f, // Camera rate damping, seconds  ( rateGainsec )
    1.00f, // Initial servo speed and target slew cap, rad/s
};

// --- Compile-Time Model Limit Checks ---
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
