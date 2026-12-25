#pragma once

// =============================================================================
// devices.hpp
// Purpose: Hardware driver declarations for the MPU6050 IMU (I2C) and the
//          STS servo bus (UART via shared SCS protocol layer).
// Notes:   Exposes per-device diagnostics for `diag imu`, `diag bus`, and
//          standalone test utilities (`imu_test`, `servo_test`).
// =============================================================================

#include <Arduino.h>
#include <Wire.h>

#include "SCS.h"
#include "gimbal.hpp"
#include "diagnostics.hpp"

// --- MPU6050 IMU Driver ---
// I2C driver for the cradle IMU. Samples are returned in the sensor frame.
class Mpu6050 {
public:
  explicit Mpu6050(std::uint8_t address) : address_(address) {}
  // Verify the device and configure its sampling rate and ranges.
  bool begin();
  ImuReadResult read(gimbal::ImuSample& sample, int* raw = nullptr);
  ImuIdentity identity() const { return identity_; }
  const ImuDiagnostics& diagnostics() const { return diagnostics_; }

private:
  bool writeRegister(std::uint8_t reg, std::uint8_t value);
  bool readRegisters(std::uint8_t reg, std::uint8_t* data, std::size_t length);
  std::uint8_t address_;
  ImuIdentity identity_ = ImuIdentity::Unknown;
  ImuDiagnostics diagnostics_;
};

// --- STS Servo Bus Driver ---
// STS position commands and feedback over the ESP32's servo UART.
class StsBus : private SCS {
public:
  explicit StsBus(HardwareSerial& serial) : SCS(0, 1), serial_(serial) {}
  // Read raw encoder position and signed velocity in ticks per second.
  bool readMotion(std::uint8_t id, int& positionTicks, int& speedTicksPerSec);
  BusResult ping(std::uint8_t id);
  int readMode(std::uint8_t id);
  bool inPositionMode(std::uint8_t id) { return readMode(id) == 0; }
  int readTorque(std::uint8_t id);
  int inspectByte(std::uint8_t id, std::uint8_t reg);
  int inspectWord(std::uint8_t id, std::uint8_t reg);
  const ServoDiagnostics& diagnostics(std::size_t axis) const { return stats_[axis]; }
  BusResult lastResult() const { return lastResult_; }
  int lastDeviceError() const { return lastDeviceError_; }
  std::uint32_t lastDurationUs() const { return lastDurationUs_; }
  // Verify the requested torque state by reading the register back.
  bool setTorque(std::uint8_t id, bool enabled);
  // Write and verify one initial position before enabling torque. Speed is in raw STS units.
  bool stageTarget(const gimbal::AxisConfig& axis, float angle, int speed, std::uint8_t acceleration);
  // Send both axes in one packet using angles in rad and speed limits in rad/s.
  void sendTargets(const gimbal::Config& config, const gimbal::JointAngles& angles,
                   const gimbal::JointAngles& speedLimits, std::uint8_t acceleration);

private:
  // Transport hooks used by the shared SCS packet implementation.
  int writeSCS(unsigned char* data, int length) override;
  int readSCS(unsigned char* data, int length) override;
  int writeSCS(unsigned char byte) override;
  void rFlushSCS() override;
  void wFlushSCS() override;

  ServoDiagnostics* statsFor(std::uint8_t id);
  BusResult responseResult() const;
  void record(std::uint8_t id, BusResult result, std::uint32_t started);
  int inspect(std::uint8_t id, std::uint8_t reg, bool word);
  HardwareSerial& serial_;
  std::array<ServoDiagnostics, gimbal::axisCount> stats_{};
  BusResult lastResult_ = BusResult::UnknownError;
  int lastDeviceError_ = -1;
  std::uint32_t lastDurationUs_ = 0;
};

// The device interfaces translate between controller units and hardware registers.
// Read fresh accelerometer and gyro data over I2C
// Read encoder feedback and verify arming writes over UART
// Broadcast the controller's roll and pitch targets in one STS packet
