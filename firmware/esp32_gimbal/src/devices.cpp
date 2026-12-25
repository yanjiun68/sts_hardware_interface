// =============================================================================
// devices.cpp
// Purpose: Implementation of the MPU6050 I2C driver and STS UART servo bus
//          adapter, including per-transaction diagnostics and readback checks.
// Notes:   See `diag imu` and `diag bus` in main.cpp for runtime inspection.
// =============================================================================

#include "devices.hpp"
#include "board_config.hpp"

#include <cstring>
namespace {

// --- Register Maps ---
// MPU6050 register addresses for configuration and the contiguous sample block.
constexpr std::uint8_t sampleRateDivider = 0x19;
constexpr std::uint8_t filterConfig = 0x1a;
constexpr std::uint8_t gyroConfig = 0x1b;
constexpr std::uint8_t accelConfig = 0x1c;
constexpr std::uint8_t interruptEnable = 0x38;
constexpr std::uint8_t interruptStatus = 0x3a;
constexpr std::uint8_t powerManagement = 0x6b;
constexpr std::uint8_t whoAmI = 0x75;

// STS register addresses for position-mode commands, torque, and encoder feedback.
constexpr std::uint8_t modeRegister = 33;
constexpr std::uint8_t torqueRegister = 40;
constexpr std::uint8_t goalAcceleration = 41;
constexpr std::uint8_t presentPosition = 56;
constexpr std::size_t positionCommandSize = 7;


// --- Low-Level Encoding & I2C Helpers ---
// MPU6050 sensor readings are signed, big-endian 16-bit values.
int signedBigEndian(const std::uint8_t* data) {
  const int value = (static_cast<int>(data[0]) << 8) | data[1];
  return value < 0x8000 ? value : value - 0x10000;
}

// Pack the seven-byte STS position command starting at the acceleration register.
void encodePosition(std::uint8_t* data, int ticks, int speed, std::uint8_t acceleration) {
  data[0] = acceleration;
  data[1] = static_cast<std::uint8_t>(ticks);
  data[2] = static_cast<std::uint8_t>(ticks >> 8);
  data[3] = 0; // Goal time, unused for speed-based positioning.
  data[4] = 0;
  data[5] = static_cast<std::uint8_t>(speed);
  data[6] = static_cast<std::uint8_t>(speed >> 8);
}

}  // namespace

bool Mpu6050::writeRegister(std::uint8_t reg, std::uint8_t value) {
  Wire.beginTransmission(address_);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool Mpu6050::readRegisters(std::uint8_t reg, std::uint8_t* data, std::size_t length) {
  Wire.beginTransmission(address_);
  Wire.write(reg);
  // Keep the I2C transaction open for the repeated start and require a complete response.
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(address_, length) != length) {
    return false;
  }
  for (std::size_t i = 0; i < length; ++i) {
    const int byte = Wire.read();
    if (byte < 0) {
      return false;
    }
    data[i] = static_cast<std::uint8_t>(byte);
  }
  return true;
}

// --- MPU6050 Initialization & Sampling ---
const char* imuIdentityName(ImuIdentity identity) {
  switch (identity) {
    case ImuIdentity::Unknown: return "UNKNOWN";
    case ImuIdentity::Standard: return "STANDARD";
    case ImuIdentity::Alternative: return "ALTERNATIVE";
    case ImuIdentity::Unsupported: return "UNSUPPORTED";
  }
  return "UNKNOWN";
}

bool Mpu6050::begin() {
  diagnostics_.ready = false;
  diagnostics_.haveSample = false;
  diagnostics_.identityByte = -1;
  diagnostics_.failedRegister = -1;
  diagnostics_.expectedRegisterValue = -1;
  diagnostics_.actualRegisterValue = -1;
  identity_ = ImuIdentity::Unknown;
  ++diagnostics_.initFailures; // Account for all early exits.
  std::uint8_t value = 0;
  if (!readRegisters(whoAmI, &value, 1)) {
    diagnostics_.failedRegister = whoAmI; // DBG: I2C read failed; check SDA/SCL wiring and pull-ups.
    return false;
  }
  diagnostics_.identityByte = value;
  identity_ = value == board::imuStandardIdentity ? ImuIdentity::Standard :
              value == board::imuAlternativeIdentity ? ImuIdentity::Alternative : ImuIdentity::Unsupported;
  if (identity_ == ImuIdentity::Unsupported ||
      (identity_ == ImuIdentity::Alternative && !board::imuAllowNonStandardIdentity)) {
    return false; // DBG: Unsupported or disallowed WHO_AM_I; inspect raw_id in `diag imu`.
  }
  if (!writeRegister(powerManagement, 0x01)) {
    diagnostics_.failedRegister = powerManagement;
    return false;
  }
  delay(40);
  const std::uint8_t settings[][2] = {
    {powerManagement, 0x01}, {filterConfig, 0x04}, {sampleRateDivider, 0x04},
    {gyroConfig, 0x08}, {accelConfig, 0x08}, {interruptEnable, 0x01},
  };
  for (const auto& setting : settings) {
    const bool readback = writeRegister(setting[0], setting[1]) && readRegisters(setting[0], &value, 1);
    if (!readback || value != setting[1]) {
      ++diagnostics_.registerFailures; // DBG: Config write/readback mismatch; see failed_register in `diag imu`.
      diagnostics_.failedRegister = setting[0];
      diagnostics_.expectedRegisterValue = setting[1];
      diagnostics_.actualRegisterValue = readback ? value : -1;
      return false;
    }
  }
  --diagnostics_.initFailures;
  diagnostics_.ready = true;
  return true;
}

ImuReadResult Mpu6050::read(gimbal::ImuSample& sample, int* raw) {
  const std::uint32_t started = micros();
  std::uint8_t data[15]{};
  ImuReadResult result = ImuReadResult::Ok;
  if (!diagnostics_.ready || !readRegisters(interruptStatus, data, sizeof(data))) {
    result = ImuReadResult::I2cError;
  } else if ((data[0] & 0x01) == 0) {
    result = ImuReadResult::NotReady;
  } else {
    int values[6] = {signedBigEndian(data + 1), signedBigEndian(data + 3), signedBigEndian(data + 5),
                     signedBigEndian(data + 9), signedBigEndian(data + 11), signedBigEndian(data + 13)};
    if (values[0] == 0 && values[1] == 0 && values[2] == 0 &&
        values[3] == 0 && values[4] == 0 && values[5] == 0) {
      result = ImuReadResult::InvalidSample; // An all-zero six-axis payload cannot establish tilt.
    } else {
      constexpr float accelScale = 1.0f / 8192.0f;
      constexpr float gyroScale = gimbal::twoPi / (360.0f * 65.5f);
      sample.accelerationG = {values[0] * accelScale, values[1] * accelScale, values[2] * accelScale};
      sample.gyroRadPerSec = {values[3] * gyroScale, values[4] * gyroScale, values[5] * gyroScale};
      if (raw) {
        for (unsigned i = 0; i < 6; ++i) {
          raw[i] = values[i];
        }
      }
    }
  }
  const std::uint32_t now = micros();
  ++diagnostics_.reads[static_cast<unsigned>(result)];
  diagnostics_.transaction.record(now - started);
  if (result == ImuReadResult::Ok) {
    if (diagnostics_.haveSample) {
      diagnostics_.sampleInterval.record(now - diagnostics_.lastSampleUs);
    }
    diagnostics_.haveSample = true;
    diagnostics_.lastSampleUs = now;
  }
  return result;
}

// --- STS Bus Diagnostics & Transactions ---
const char* busResultName(BusResult result) {
  switch (result) {
    case BusResult::Ok: return "ok";
    case BusResult::Timeout: return "timeout";
    case BusResult::PartialResponse: return "partial_response";
    case BusResult::InvalidHeader: return "invalid_header";
    case BusResult::InvalidId: return "invalid_id";
    case BusResult::InvalidLength: return "invalid_length";
    case BusResult::ChecksumError: return "checksum";
    case BusResult::DeviceError: return "device_error";
    case BusResult::RegisterMismatch: return "register_mismatch";
    case BusResult::InvalidEncoder: return "invalid_encoder";
    case BusResult::NoAckExpected: return "no_ack_expected";
    default: return "unknown";
  }
}

BusResult StsBus::responseResult() const {
  switch (lastResponse()) {
    case Response::Ok: return Error ? BusResult::DeviceError : BusResult::Ok;
    case Response::Timeout: return BusResult::Timeout;
    case Response::Partial: return BusResult::PartialResponse;
    case Response::Header: return BusResult::InvalidHeader;
    case Response::Id: return BusResult::InvalidId;
    case Response::Length: return BusResult::InvalidLength;
    case Response::Checksum: return BusResult::ChecksumError;
    case Response::NoAckExpected: return BusResult::NoAckExpected;
    default: return BusResult::UnknownError;
  }
}

ServoDiagnostics* StsBus::statsFor(std::uint8_t id) {
  for (std::size_t axis = 0; axis < gimbal::axisCount; ++axis) {
    if (board::control.axes[axis].id == id) {
      return &stats_[axis];
    }
  }
  return nullptr;
}

void StsBus::record(std::uint8_t id, BusResult result, std::uint32_t started) {
  const std::uint32_t now = micros();
  lastDurationUs_ = now - started;
  lastResult_ = result;
  lastDeviceError_ = lastResponse() == Response::Ok ? Error : -1;
  if (auto* stats = statsFor(id)) {
    ++stats->readAttempts;
    ++stats->reads[static_cast<unsigned>(result)];
    stats->lastResult = result;
    stats->latency.record(lastDurationUs_);
    if (lastDeviceError_ >= 0) {
      stats->lastResponseUs = now;
      stats->haveResponse = true;
      stats->deviceError.set(lastDeviceError_, now);
    }
    if (result == BusResult::Ok) {
      stats->consecutiveFailures = 0;
    } else {
      ++stats->consecutiveFailures;
      stats->torque.valid = false; // DBG: Any bus error invalidates cached torque state until re-read.
    }
  }
}

BusResult StsBus::ping(std::uint8_t id) {
  const auto started = micros();
  Ping(id);
  record(id, responseResult(), started);
  return lastResult_;
}

int StsBus::inspect(std::uint8_t id, std::uint8_t reg, bool word) {
  const auto started = micros();
  const int value = word ? readWord(id, reg) : readByte(id, reg);
  record(id, responseResult(), started);
  return lastResult_ == BusResult::Ok ? value : -1;
}

int StsBus::inspectByte(std::uint8_t id, std::uint8_t reg) { return inspect(id, reg, false); }
int StsBus::inspectWord(std::uint8_t id, std::uint8_t reg) { return inspect(id, reg, true); }

bool StsBus::readMotion(std::uint8_t id, int& positionTicks, int& speedTicksPerSec) {
  const auto started = micros();
  std::uint8_t data[4]{};
  Read(id, presentPosition, data, sizeof(data));
  auto result = responseResult();
  if (result == BusResult::Ok) {
    positionTicks = data[0] | (static_cast<int>(data[1]) << 8);
    const int speed = data[2] | (static_cast<int>(data[3]) << 8);
    const int magnitude = speed & 0x7fff;
    speedTicksPerSec = (speed & 0x8000) ? -magnitude : magnitude;
    if (positionTicks > gimbal::maxEncoder) {
      result = BusResult::InvalidEncoder;
    }
    if (auto* stats = statsFor(id)) {
      stats->encoder.set(positionTicks, micros());
      stats->velocity.set(speedTicksPerSec, micros());
    }
  }
  record(id, result, started);
  return result == BusResult::Ok;
}

int StsBus::readMode(std::uint8_t id) {
  const int mode = inspectByte(id, modeRegister);
  if (mode >= 0) {
    if (auto* stats = statsFor(id)) {
      stats->mode.set(mode, micros());
    }
  }
  return mode;
}

int StsBus::readTorque(std::uint8_t id) {
  const auto started = micros();
  const int torque = readByte(id, torqueRegister);
  auto result = responseResult();
  if (result == BusResult::Ok && torque != 0 && torque != 1) {
    result = BusResult::RegisterMismatch;
  }
  record(id, result, started);
  if (result != BusResult::Ok) {
    return -1;
  }
  if (auto* stats = statsFor(id)) {
    stats->torque.set(torque, micros());
  }
  return torque;
}

bool StsBus::setTorque(std::uint8_t id, bool enabled) {
  const auto started = micros();
  TorqueCheck check;
  check.requested = enabled ? 1 : 0;
  writeByte(id, torqueRegister, check.requested);
  check.write = responseResult();
  check.writeDeviceError = lastResponse() == Response::Ok ? Error : -1;
  check.actual = readByte(id, torqueRegister);
  check.read = responseResult();
  check.deviceError = lastResponse() == Response::Ok ? Error : -1;
  check.durationUs = micros() - started;
  check.result = verifyRegister(check.read, check.actual, check.requested);
  if (enabled && check.result == BusResult::Ok && check.write == BusResult::DeviceError) {
    check.result = BusResult::DeviceError; // DBG: Torque-on write reported servo error status; reject arming.
  }
  record(id, check.result, started);
  if (auto* stats = statsFor(id)) {
    stats->torqueCheck = check;
    if (check.result == BusResult::Ok) {
      stats->torque.set(check.actual, micros());
    }
  }
  return check.result == BusResult::Ok;
}

bool StsBus::stageTarget(const gimbal::AxisConfig& axis, float angle, int speed, std::uint8_t acceleration) {
  const int ticks = gimbal::positionToEncoder(axis, angle);
  std::uint8_t data[positionCommandSize];
  encodePosition(data, ticks, speed, acceleration);
  genWrite(axis.id, goalAcceleration, data, sizeof(data));
  const auto started = micros();
  std::uint8_t actual[positionCommandSize]{};
  Read(axis.id, goalAcceleration, actual, sizeof(actual));
  const auto result = responseResult();
  record(axis.id, verifyRegister(result, std::memcmp(actual, data, sizeof(data)), 0), started);
  return lastResult_ == BusResult::Ok;
}

void StsBus::sendTargets(const gimbal::Config& config, const gimbal::JointAngles& angles,
                         const gimbal::JointAngles& speedLimits, std::uint8_t acceleration) {
  std::uint8_t ids[gimbal::axisCount];
  std::uint8_t data[gimbal::axisCount * positionCommandSize];
  for (std::size_t axis = 0; axis < gimbal::axisCount; ++axis) {
    ids[axis] = config.axes[axis].id;
    encodePosition(data + axis * positionCommandSize,
                   gimbal::positionToEncoder(config.axes[axis], angles[axis]),
                   gimbal::speedToEncoder(speedLimits[axis]), acceleration);
  }
  // Broadcast both goals together. Subsequent position reads provide feedback.
  syncWrite(ids, gimbal::axisCount, goalAcceleration, data, positionCommandSize);
}

// --- SCS UART Transport Hooks ---
int StsBus::writeSCS(unsigned char* data, int length) { return serial_.write(data, length); }
int StsBus::writeSCS(unsigned char byte) { return serial_.write(byte); }

// Return the bytes received within the UART deadline so SCS can reject a short reply.
int StsBus::readSCS(unsigned char* data, int length) {
  const std::uint32_t started = micros();
  int count = 0;
  while (count < length && static_cast<std::uint32_t>(micros() - started) < board::servoTimeoutUs) {
    const int byte = serial_.read();
    if (byte >= 0) {
      data[count++] = static_cast<unsigned char>(byte);
    } else {
      delayMicroseconds(10);
    }
  }
  return count;
}

void StsBus::rFlushSCS() {
  for (int remaining = serial_.available(); remaining > 0; --remaining) {
    serial_.read();
  }
}

void StsBus::wFlushSCS() { serial_.flush(true); }

// The hardware drivers exchange I2C samples and STS register packets.
// IF the IMU reports a fresh sample
//   Decode and scale acceleration and angular velocity
// Read STS position and signed speed when polled
// FOR EACH position target
//   Convert joint angle and speed limit to STS units
// Send both targets in one UART broadcast
