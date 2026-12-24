#include "board_config.hpp"
#include "devices.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>

namespace {

using gimbal::Fault;
using gimbal::State;

// Schedule IMU reads at 200 Hz, target writes at 50 Hz, and USB telemetry at 10 Hz.
constexpr std::uint32_t imuPeriodUs = 5000;
constexpr std::uint32_t servoPollPeriodUs = 10000; // One axis per slot, 50 Hz per axis.
constexpr std::uint32_t targetPeriodUs = 20000;
constexpr std::uint32_t telemetryPeriodUs = 100000;
constexpr std::uint32_t calibrationTimeoutUs = 10000000;

HardwareSerial servoSerial(1);
StsBus servos(servoSerial);
Mpu6050 imu(board::imuAddress);
gimbal::Controller controller(board::control);

bool configured = false;
bool imuReady = false;
bool streaming = false;
std::size_t nextAxis = 0;
std::array<std::uint32_t, gimbal::axisCount> servoMisses{};
std::uint32_t imuMisses = 0;
std::uint32_t lastImuPollUs = 0;
std::uint32_t lastServoPollUs = 0;
std::uint32_t lastTargetUs = 0;
std::uint32_t maxTargetIntervalUs = 0;
std::uint32_t lastTelemetryUs = 0;
std::uint32_t calibrationStartedUs = 0;

// Try both servos even if one fails to confirm, then report each result over USB.
bool disableTorque() {
  std::array<bool, gimbal::axisCount> confirmed{};
  bool allConfirmed = true;
  for (std::size_t axis = 0; axis < gimbal::axisCount; ++axis) {
    confirmed[axis] = servos.setTorque(board::control.axes[axis].id, false);
    allConfirmed &= confirmed[axis];
  }
  for (std::size_t axis = 0; axis < gimbal::axisCount; ++axis) {
    Serial.printf("# servo %u torque off %s\n", static_cast<unsigned>(board::control.axes[axis].id),
                  confirmed[axis] ? "confirmed" : "unconfirmed");
  }
  return allConfirmed;
}

// Stop target updates before attempting to disable torque. Keep the original fault if one exists.
void stop(Fault fault) {
  if (fault == Fault::None) {
    controller.disarm();
  } else {
    controller.latchFault(fault);
  }
  if (!disableTorque() && controller.fault() == Fault::None) {
    controller.latchFault(Fault::TorqueOffUnconfirmed);
  }
  if (controller.fault() != Fault::None) {
    Serial.printf("# fault %s\n", gimbal::faultName(controller.fault()));
  }
}

// Count failed reads without refreshing the last valid sample's timestamp.
bool sampleServo(std::size_t axis) {
  int positionTicks = 0;
  int speedTicksPerSec = 0;
  if (!servos.readMotion(board::control.axes[axis].id, positionTicks, speedTicksPerSec)) {
    ++servoMisses[axis];
    return false;
  }
  controller.sampleServo(axis, positionTicks, speedTicksPerSec, micros());
  return true;
}

// Reinitialize the IMU before collecting a fresh stationary reference pose.
void calibrate() {
  if (!controller.beginCalibration()) {
    Serial.println("# disarm before calibrating");
    return;
  }
  imuReady = imu.begin();
  if (!imuReady) {
    controller.latchFault(Fault::ImuStale);
    Serial.println("# MPU6050 unavailable, check wiring or address");
    return;
  }
  calibrationStartedUs = micros();
  Serial.println("# hold the camera level and still until calibration completes");
}

void arm() {
  if (board::imuAllowNonStandardIdentity &&
      !board::imuCompatibilityValidated) {

    Serial.println(
        "# Arm refused: IMU compatibility not validated"
    );

    return;
  }

  
  if (controller.state() == State::Armed) {
    return;
  }
  if (!board::control.travelVerified || !controller.calibrated()) {
    Serial.printf("# arm refused: %s\n", controller.prepareArm(micros()));
    return;
  }
  if (!disableTorque()) {
    controller.latchFault(Fault::TorqueOffUnconfirmed);
    return;
  }
  // Take fresh encoder readings with torque off so the initial goals match the current pose.
  for (std::size_t axis = 0; axis < gimbal::axisCount; ++axis) {
    if (!sampleServo(axis)) {
      controller.invalidateServo(axis);
    }
  }
  if (const char* reason = controller.prepareArm(micros())) {
    Serial.printf("# arm refused: %s\n", reason);
    return;
  }
  // Check position mode and verify both initial goals before enabling torque on either servo.
  const auto targets = controller.target();
  const int speed = gimbal::speedToEncoder(board::control.maxSpeedRadPerSec);
  for (std::size_t axis = 0; axis < gimbal::axisCount; ++axis) {
    const auto& config = board::control.axes[axis];
    if (!servos.inPositionMode(config.id) ||
        !servos.stageTarget(config, targets[axis], speed, board::servoAcceleration)) {
      stop(Fault::ArmingFailed);
      Serial.printf("# servo %u: could not verify position mode and initial target\n",
                    static_cast<unsigned>(config.id));
      return;
    }
  }
  // Check feedback freshness on both sides of the torque-enable sequence.
  auto problem = controller.staleFeedback(micros());
  if (problem != Fault::None) {
    stop(problem);
    return;
  }
  for (const auto& axis : board::control.axes) {
    if (!servos.setTorque(axis.id, true)) {
      stop(Fault::ArmingFailed);
      Serial.printf("# servo %u: could not verify torque enable\n", static_cast<unsigned>(axis.id));
      return;
    }
  }
  const std::uint32_t now = micros();
  problem = controller.staleFeedback(now);
  if (problem != Fault::None) {
    stop(problem);
    return;
  }
  controller.activate(now);
  lastTargetUs = now;
  maxTargetIntervalUs = 0;
  Serial.println("# armed");
}

void printStatus() {
  const auto tilt = controller.cameraTilt();
  const auto position = controller.position();
  const auto target = controller.target();
  const auto velocity = controller.velocity();
  const auto speedReference = controller.speedReference();
  const auto speedLimit = controller.speedLimit();
  char line[320];
  const int length = std::snprintf(line, sizeof(line),
      "%lu,%s,%s,%d,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%lu,%lu,%lu,%lu\n",
      static_cast<unsigned long>(millis()), gimbal::stateName(controller.state()),
      gimbal::faultName(controller.fault()), controller.calibrating(), controller.calibrated(),
      tilt[0], tilt[1], position[0], position[1], target[0], target[1],
      velocity[0], velocity[1], speedReference[0], speedReference[1], speedLimit[0], speedLimit[1],
      static_cast<unsigned long>(imuMisses), static_cast<unsigned long>(servoMisses[0]),
      static_cast<unsigned long>(servoMisses[1]), static_cast<unsigned long>(maxTargetIntervalUs));
  // Skip this CSV row if it will not fit in the USB transmit buffer immediately.
  if (length > 0 && length < static_cast<int>(sizeof(line)) && Serial.availableForWrite() >= length) {
    Serial.write(reinterpret_cast<const std::uint8_t*>(line), length);
  }
}

// Keep help and telemetry available even when board configuration blocks hardware commands.
void handleCommand(const char* command) {
  if (std::strcmp(command, "help") == 0) {
    Serial.println("# calibrate | arm | disarm | status | stream on | stream off");
  } else if (std::strcmp(command, "status") == 0) {
    printStatus();
  } else if (std::strcmp(command, "stream on") == 0) {
    streaming = true;
    Serial.println("# ms,state,fault,calibrating,calibrated,roll_rad,pitch_rad,roll_joint_rad,pitch_joint_rad,"
                   "roll_goal_rad,pitch_goal_rad,roll_speed_rad_s,pitch_speed_rad_s,roll_ref_rad_s,"
                   "pitch_ref_rad_s,roll_cap_rad_s,pitch_cap_rad_s,imu_misses,roll_misses,pitch_misses,max_target_interval_us");
  } else if (std::strcmp(command, "stream off") == 0) {
    streaming = false;
  } else if (!configured) {
    Serial.println("# fix board configuration before running a hardware command");
  } else if (std::strcmp(command, "calibrate") == 0) {
    calibrate();
  } else if (std::strcmp(command, "arm") == 0) {
    arm();
  } else if (std::strcmp(command, "disarm") == 0) {
    stop(Fault::None);
  } else {
    Serial.println("# unknown command, use help");
  }
}

// Bound USB input work per loop and discard overlong commands at the next newline.
void pollConsole() {
  static char line[32];
  static std::size_t used = 0;
  static bool overflow = false;
  for (int budget = 48; budget > 0 && Serial.available() > 0; --budget) {
    const int byte = Serial.read();
    if (byte == '\n' || byte == '\r') {
      if (used && !overflow) {
        line[used] = '\0';
        handleCommand(line);
      }
      used = 0;
      overflow = false;
    } else if (used < sizeof(line) - 1) {
      line[used++] = static_cast<char>(byte);
    } else {
      overflow = true;
    }
  }
}

// Debounce the switch. A press while armed disarms. Releasing after a short press
// requests arming, and releasing after a hold of at least one second requests calibration.
void pollButton() {
  if (board::armButton < 0) {
    return;
  }
  static bool rawPressed = digitalRead(board::armButton) == LOW;
  static bool stablePressed = rawPressed;
  static bool consumed = rawPressed; // A button held at reset may not arm the servos.
  static std::uint32_t changedAtMs = millis();
  static std::uint32_t pressedAtMs = 0;
  const std::uint32_t now = millis();
  const bool pressed = digitalRead(board::armButton) == LOW;
  if (pressed != rawPressed) {
    rawPressed = pressed;
    changedAtMs = now;
  }
  if (stablePressed == rawPressed || now - changedAtMs < 30) {
    return;
  }
  stablePressed = rawPressed;
  if (stablePressed) {
    pressedAtMs = now;
    consumed = controller.state() == State::Armed;
    if (consumed) {
      stop(Fault::None);
    }
  } else if (!consumed) {
    if (now - pressedAtMs >= 1000) {
      calibrate();
    } else {
      arm();
    }
  }
}

void pollImu(std::uint32_t now) {
  if (!imuReady || now - lastImuPollUs < imuPeriodUs) {
    return;
  }
  lastImuPollUs = now;
  gimbal::ImuSample sample{};
  if (!imu.read(sample)) {
    ++imuMisses;
    return;
  }
  // The filter expects the accelerometer and gyro in the same camera coordinate frame.
  sample.accelerationG = gimbal::toCameraFrame(sample.accelerationG, board::imuToCamera);
  sample.gyroRadPerSec = gimbal::toCameraFrame(sample.gyroRadPerSec, board::imuToCamera);
  const bool wasCalibrating = controller.calibrating();
  controller.sampleImu(sample, micros());
  if (wasCalibrating && controller.calibrated()) {
    Serial.println("# calibration complete, ready for arm checks");
  }
}

}  // namespace

// Validate board settings before opening hardware buses and attempt to start with torque off.
void setup() {
  Serial.setTxBufferSize(512);
  Serial.begin(115200);
  configured = gimbal::validConfig(board::control) && gimbal::validMount(board::imuToCamera);
  if (!configured) {
    Serial.println("# invalid IDs, axis limits, or IMU mounting transform");
    return;
  }
  if (board::armButton >= 0) {
    pinMode(board::armButton, INPUT_PULLUP);
  }
  servoSerial.begin(1000000, SERIAL_8N1, board::servoRx, board::servoTx);
  if (!disableTorque()) {
    controller.latchFault(Fault::TorqueOffUnconfirmed);
  }
  if (Wire.begin(
        board::imuSda,
        board::imuScl,
        board::imuClockHz)) {

  Wire.setTimeOut(board::imuTimeoutMs);

  Serial.printf(
      "# IMU I2C frequency: %lu Hz\n",
      static_cast<unsigned long>(board::imuClockHz)
  );

  imuReady = imu.begin();
  }
  if (!imuReady) {
    Serial.println("# MPU6050 unavailable");
  }
  Serial.println("# hold the camera level and use calibrate, or hold the local button for one second");
}

void loop() {
  if (configured) {
    // Check old sample ages before a new sample can hide a missed control interval.
    if (controller.state() == State::Armed) {
      const auto problem = controller.staleFeedback(micros());
      if (problem != Fault::None) {
        stop(problem);
      }
    }
    pollButton();
    pollImu(micros());
    const std::uint32_t now = micros();
    if (controller.calibrating() && now - calibrationStartedUs > calibrationTimeoutUs) {
      stop(Fault::CalibrationTimeout);
    }
    if (now - lastServoPollUs >= servoPollPeriodUs) {
      // Alternate reads so each pass waits for at most one servo response in this polling block.
      lastServoPollUs = now;
      sampleServo(nextAxis);
      nextAxis = (nextAxis + 1) % gimbal::axisCount;
    }

    const std::uint32_t controlTime = micros();
    if (controller.state() == State::Armed && controlTime - lastTargetUs >= targetPeriodUs) {
      maxTargetIntervalUs = std::max(maxTargetIntervalUs, controlTime - lastTargetUs);
      lastTargetUs = controlTime;
      // Send fresh commands for both axes together after the controller checks feedback.
      if (controller.updateTargets(controlTime)) {
        servos.sendTargets(board::control, controller.target(),
                           controller.speedLimit(), board::servoAcceleration);
      } else {
        stop(controller.fault());
      }
    }
  }
  pollConsole();
  const std::uint32_t now = micros();
  if (streaming && now - lastTelemetryUs >= telemetryPeriodUs) {
    lastTelemetryUs = now;
    printStatus();
  }
  delay(1);
}

// The ESP32 application owns hardware, loop timing, and the console.
// Validate the configuration, initialize hardware, and request torque off
// WHILE running
//   IF armed and existing feedback is stale
//     Latch the fault and request torque off
//   Poll the button, IMU, and alternating servo feedback
//   IF armed and a target update is due
//     Send both targets if feedback is valid
//     Stop and request torque off if a fault occurs
//   Service USB commands and publish telemetry when due
