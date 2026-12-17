#pragma once

#include <Arduino.h>
#include <Wire.h>

#include "SCS.h"
#include "gimbal.hpp"

// I2C driver for the cradle IMU. Samples are returned in the sensor frame.
class Mpu6050 {
public:
  explicit Mpu6050(std::uint8_t address) : address_(address) {}
  // Verify the device and configure its sampling rate and ranges.
  bool begin();
  // Return true when a fresh sample was read and converted to g and rad/s.
  bool read(gimbal::ImuSample& sample);

private:
  bool writeRegister(std::uint8_t reg, std::uint8_t value);
  bool readRegisters(std::uint8_t reg, std::uint8_t* data, std::size_t length);
  std::uint8_t address_;
};

// STS position commands and feedback over the ESP32's servo UART.
class StsBus : private SCS {
public:
  explicit StsBus(HardwareSerial& serial) : SCS(0, 1), serial_(serial) {}
  // Read raw encoder position and signed velocity in ticks per second.
  bool readMotion(std::uint8_t id, int& positionTicks, int& speedTicksPerSec);
  bool inPositionMode(std::uint8_t id);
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

  HardwareSerial& serial_;
};

// The device interfaces translate between controller units and hardware registers.
// Read fresh accelerometer and gyro data over I2C
// Read encoder feedback and verify arming writes over UART
// Broadcast the controller's roll and pitch targets in one STS packet
