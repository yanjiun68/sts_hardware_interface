#include "devices.hpp"
#include "board_config.hpp"
namespace {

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
constexpr std::uint8_t goalPosition = 42;
constexpr std::uint8_t presentPosition = 56;
constexpr std::size_t positionCommandSize = 7;
constexpr std::uint32_t servoTimeoutUs = 3000;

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

bool Mpu6050::begin() {
  std::uint8_t identity = 0;

  // Stage 1: Verify I2C communication.
  if (!readRegisters(whoAmI, &identity, 1)) {
    Serial.println("# IMU identity read failed");
    return false;
  }

  Serial.printf("# IMU WHO_AM_I: 0x%02X\n",
                static_cast<unsigned>(identity));

  // Stage 2: Select standard or compatibility mode.
  if (identity == board::imuStandardIdentity) {
    Serial.println("# Standard MPU6050 detected");
  }
  else if (
      board::imuAllowNonStandardIdentity &&
      identity == board::imuAlternativeIdentity
  ) {
    Serial.println("# WARNING: Non-standard IMU identity");
    Serial.println("# IMU compatibility mode enabled");
  }
  else {
    Serial.println("# Unsupported IMU identity");
    return false;
  }

  // Stage 3: Wake sensor and select gyro PLL.
  if (!writeRegister(powerManagement, 0x01)) {
    Serial.println("# IMU wake-up failed");
    return false;
  }

  delay(40);

  // Stage 4: Configure and verify each register.
  const auto configureRegister =
      [this](std::uint8_t reg, std::uint8_t expected) -> bool {

    if (!writeRegister(reg, expected)) {
      Serial.printf("# IMU write failed: 0x%02X\n", reg);
      return false;
    }

    std::uint8_t actual = 0;

    if (!readRegisters(reg, &actual, 1)) {
      Serial.printf("# IMU readback failed: 0x%02X\n", reg);
      return false;
    }

    if (actual != expected) {
      Serial.printf(
          "# IMU register 0x%02X mismatch: "
          "expected 0x%02X, received 0x%02X\n",
          reg, expected, actual
      );

      return false;
    }

    Serial.printf(
        "# IMU register 0x%02X = 0x%02X [PASS]\n",
        reg, actual
    );

    return true;
  };

  // Stage 5: Preserve original gimbal configuration.
  if (!configureRegister(powerManagement, 0x01) ||
      !configureRegister(filterConfig, 0x04) ||
      !configureRegister(sampleRateDivider, 0x04) ||
      !configureRegister(gyroConfig, 0x08) ||
      !configureRegister(accelConfig, 0x08) ||
      !configureRegister(interruptEnable, 0x01)) {

    Serial.println("# IMU register compatibility failed");
    return false;
  }

  Serial.println("# IMU initialization successful");

  return true;
}

bool Mpu6050::read(gimbal::ImuSample& sample) {
  std::uint8_t data[15]{}; // Status, accelerometer XYZ, temperature, gyro XYZ.
  if (!readRegisters(interruptStatus, data, sizeof(data)) || (data[0] & 0x01) == 0) {
    return false;
  }
  // These scale factors match the accelerometer and gyro ranges selected in begin().
  constexpr float accelScale = 1.0f / 8192.0f;
  constexpr float gyroScale = gimbal::twoPi / (360.0f * 65.5f);
  sample.accelerationG = {signedBigEndian(data + 1) * accelScale,
                          signedBigEndian(data + 3) * accelScale,
                          signedBigEndian(data + 5) * accelScale};
  sample.gyroRadPerSec = {signedBigEndian(data + 9) * gyroScale,
                         signedBigEndian(data + 11) * gyroScale,
                         signedBigEndian(data + 13) * gyroScale};
  return true;
}

bool StsBus::readMotion(std::uint8_t id, int& positionTicks, int& speedTicksPerSec) {
  std::uint8_t data[4];
  if (Read(id, presentPosition, data, sizeof(data)) != static_cast<int>(sizeof(data)) || Error != 0) {
    return false;
  }
  positionTicks = data[0] | (static_cast<int>(data[1]) << 8);
  // STS speed feedback uses the high bit for direction and the other bits for magnitude.
  const int speed = data[2] | (static_cast<int>(data[3]) << 8);
  const int magnitude = speed & 0x7fff;
  speedTicksPerSec = (speed & 0x8000) ? -magnitude : magnitude;
  return positionTicks <= gimbal::maxEncoder;
}

bool StsBus::inPositionMode(std::uint8_t id) {
  return readByte(id, modeRegister) == 0 && Error == 0;
}

bool StsBus::setTorque(std::uint8_t id, bool enabled) {
  const std::uint8_t value = enabled ? 1 : 0;
  writeByte(id, torqueRegister, value);
  // A servo may be configured to suppress write acknowledgments. Verify the actual register.
  const int actual = readByte(id, torqueRegister);
  return actual == value && (!enabled || Error == 0);
}

bool StsBus::stageTarget(const gimbal::AxisConfig& axis, float angle, int speed, std::uint8_t acceleration) {
  const int ticks = gimbal::positionToEncoder(axis, angle);
  std::uint8_t data[positionCommandSize];
  encodePosition(data, ticks, speed, acceleration);
  genWrite(axis.id, goalAcceleration, data, sizeof(data));
  return readWord(axis.id, goalPosition) == ticks && Error == 0;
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

int StsBus::writeSCS(unsigned char* data, int length) { return serial_.write(data, length); }
int StsBus::writeSCS(unsigned char byte) { return serial_.write(byte); }

// Return the bytes received within the UART deadline so SCS can reject a short reply.
int StsBus::readSCS(unsigned char* data, int length) {
  const std::uint32_t started = micros();
  int count = 0;
  while (count < length && static_cast<std::uint32_t>(micros() - started) < servoTimeoutUs) {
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
