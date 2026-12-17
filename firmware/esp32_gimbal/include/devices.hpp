#pragma once

#include <Arduino.h>
#include <Wire.h>

#include "SCS.h"
#include "gimbal.hpp"

class Mpu6050 {
public:
  explicit Mpu6050(std::uint8_t address) : address_(address) {}
  bool begin();
  bool read(gimbal::ImuSample& sample);

private:
  bool writeRegister(std::uint8_t reg, std::uint8_t value);
  bool readRegisters(std::uint8_t reg, std::uint8_t* data, std::size_t length);
  std::uint8_t address_;
};

class StsBus : private SCS {
public:
  explicit StsBus(HardwareSerial& serial) : SCS(0, 1), serial_(serial) {}
  bool readMotion(std::uint8_t id, int& positionTicks, int& speedTicksPerSec);
  bool inPositionMode(std::uint8_t id);
  bool setTorque(std::uint8_t id, bool enabled);
  bool stageTarget(const gimbal::AxisConfig& axis, float angle, int speed, std::uint8_t acceleration);
  void sendTargets(const gimbal::Config& config, const gimbal::JointAngles& angles,
                   const gimbal::JointAngles& speedLimits, std::uint8_t acceleration);

private:
  int writeSCS(unsigned char* data, int length) override;
  int readSCS(unsigned char* data, int length) override;
  int writeSCS(unsigned char byte) override;
  void rFlushSCS() override;
  void wFlushSCS() override;

  HardwareSerial& serial_;
};
