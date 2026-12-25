// =============================================================================
// gimbal.cpp
// Purpose: Core leveling controller math, calibration state machine, feedback
//          freshness/travel checks, and per-axis velocity PID calculation.
// Notes:   Hardware-independent; unit-tested via test/controller_test.cpp.
// =============================================================================

#include "gimbal.hpp"

#include <algorithm>
#include <cmath>

namespace gimbal {
namespace {

// --- Vector Math & Travel Helpers ---
// The 12-bit encoder covers one revolution. Allow two counts of tolerance on feedback checks.
constexpr float encoderStepRad = twoPi / 4096.0f;
constexpr float encoderTravelTolerance = 2.0f * encoderStepRad;

Vector3 add(Vector3 a, Vector3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vector3 scale(Vector3 v, float s) { return {v.x * s, v.y * s, v.z * s}; }
float dot(Vector3 a, Vector3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

Vector3 cross(Vector3 a, Vector3 b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

Vector3 unit(Vector3 v) { return scale(v, 1.0f / std::sqrt(dot(v, v))); }

bool withinTravel(const AxisConfig& axis, float angle) {
  return angle >= axis.lowerRad - encoderTravelTolerance &&
         angle <= axis.upperRad + encoderTravelTolerance;
}

}  // namespace

// --- Configuration Validation & Unit Conversions ---
// Check gains, unique bus IDs, and whether the requested travel fits the raw encoder range.
bool validConfig(const Config& config) {
  if (!(config.positionGain > 0.0f && std::isfinite(config.positionGain) &&
        config.rateGainSec >= 0.0f && std::isfinite(config.rateGainSec) &&
        config.maxSpeedRadPerSec >= encoderStepRad &&
        config.maxSpeedRadPerSec <= 3400.0f * encoderStepRad) ||
      config.axes[0].id == config.axes[1].id) {
    return false;
  }
  for (const auto& axis : config.axes) {
    if (axis.id < 1 || axis.id > 253 || axis.center < 0 || axis.center > maxEncoder ||
        (axis.encoderDirection != 1 && axis.encoderDirection != -1)) {
      return false;
    }
    const auto& gains = axis.velocityPid;
    if (!(gains.kp >= 0.0f && std::isfinite(gains.kp) && gains.ki >= 0.0f &&
          std::isfinite(gains.ki) && gains.kd >= 0.0f && std::isfinite(gains.kd))) {
      return false;
    }
    const float first = encoderToPosition(axis, 0);
    const float last = encoderToPosition(axis, maxEncoder);
    if (!(axis.lowerRad < 0.0f && axis.upperRad > 0.0f &&
          axis.lowerRad >= std::min(first, last) && axis.upperRad <= std::max(first, last))) {
      return false;
    }
  }
  return true;
}

// The signed axis mapping must be a right-handed basis for cross products to preserve direction.
bool validMount(const std::array<int, 3>& mount) {
  for (const int axis : mount) {
    if (axis == 0 || axis < -3 || axis > 3) {
      return false;
    }
  }
  const auto x = toCameraFrame({1.0f, 0.0f, 0.0f}, mount);
  const auto y = toCameraFrame({0.0f, 1.0f, 0.0f}, mount);
  const auto z = toCameraFrame({0.0f, 0.0f, 1.0f}, mount);
  return dot(cross(x, y), z) == 1.0f;
}

Vector3 toCameraFrame(Vector3 sensor, const std::array<int, 3>& mount) {
  const float xyz[] = {sensor.x, sensor.y, sensor.z};
  const auto component = [&](int axis) { return xyz[std::abs(axis) - 1] * (axis < 0 ? -1.0f : 1.0f); };
  return {component(mount[0]), component(mount[1]), component(mount[2])};
}

// Apply the software travel bounds before rounding to a servo encoder count.
int positionToEncoder(const AxisConfig& axis, float radians) {
  const float bounded = std::max(axis.lowerRad, std::min(axis.upperRad, radians));
  const int ticks = axis.center + static_cast<int>(std::lround(axis.encoderDirection * bounded / encoderStepRad));
  return std::max(0, std::min(maxEncoder, ticks));
}

float encoderToPosition(const AxisConfig& axis, int ticks) {
  return (ticks - axis.center) * axis.encoderDirection * encoderStepRad;
}

float encoderToVelocity(const AxisConfig& axis, int signedTicksPerSec) {
  return signedTicksPerSec * axis.encoderDirection * encoderStepRad;
}

int speedToEncoder(float radiansPerSec) {
  // An STS speed of zero asks the servo to use its default speed.
  return std::max(1, static_cast<int>(std::floor(radiansPerSec / encoderStepRad)));
}

// --- State & Fault Naming ---
// Use stable text labels in the console and telemetry.
const char* stateName(State state) {
  switch (state) {
    case State::Disarmed: return "disarmed";
    case State::Armed: return "armed";
    case State::Fault: return "fault";
  }
  return "unknown";
}

const char* faultName(Fault fault) {
  switch (fault) {
    case Fault::None: return "none";
    case Fault::ImuStale: return "imu_stale";
    case Fault::OuterStale: return "outer_stale";
    case Fault::InnerStale: return "inner_stale";
    case Fault::OuterOutsideTravel: return "outer_outside_travel";
    case Fault::InnerOutsideTravel: return "inner_outside_travel";
    case Fault::CalibrationTimeout: return "calibration_timeout";
    case Fault::ArmingFailed: return "arming_failed";
    case Fault::TorqueOffUnconfirmed: return "torque_off_unconfirmed";
  }
  return "unknown";
}

// --- Controller Calibration & IMU Filtering ---
Controller::Controller(const Config& config) : config_(config) {}

// Discard the previous reference and wait for a new stationary sample window.
bool Controller::beginCalibration() {
  if (state_ == State::Armed) {
    return false;
  }
  calibrating_ = true;
  calibrated_ = false;
  haveImu_ = false;
  calibration_ = {};
  return true;
}

void Controller::sampleImu(const ImuSample& sample, std::uint32_t nowUs) {
  const float accelG = std::sqrt(dot(sample.accelerationG, sample.accelerationG));
  const float rateSquared = dot(sample.gyroRadPerSec, sample.gyroRadPerSec);
  if (!std::isfinite(accelG) || !std::isfinite(rateSquared)) {
    noteInvalidCalibrationSample();
    return;
  }
  const std::uint32_t elapsedUs = nowUs - lastImuUs_;
  const bool continuous = haveImu_ && elapsedUs <= maxImuAgeUs;
  lastImuUs_ = nowUs;
  haveImu_ = true;
  // Use accelerometer data as a gravity reference only when its magnitude is near 1 g.
  const bool gravityPlausible = accelG >= 0.90f && accelG <= 1.10f;

  if (calibrating_) {
    calibration_.accelerationG = accelG;
    calibration_.gyroRadSec = std::sqrt(rateSquared);
    const bool gyroRejected = rateSquared > 0.08f * 0.08f;
    if (!gravityPlausible || gyroRejected) {
      calibration_.gravityRejects += !gravityPlausible;
      calibration_.gyroRejects += gyroRejected;
      calibration_.lastRejection = !gravityPlausible ? "gravity" : "motion"; // DBG: Check `diag calibration` if stuck.
      calibration_.consecutive = 0;
      return;
    }
    const auto down = scale(sample.accelerationG, -1.0f / accelG);
    if (calibration_.consecutive && !continuous) {
      ++calibration_.timingResets;
      calibration_.lastRejection = "timing_gap";
      calibration_.consecutive = 0;
    } else if (calibration_.consecutive && dot(down, firstDown_) < 0.9986f) {
      ++calibration_.orientationResets;
      calibration_.lastRejection = "orientation_change";
      calibration_.consecutive = 0;
    }
    if (calibration_.consecutive == 0) {
      firstDown_ = down;
      downSum_ = {};
      gyroSum_ = {};
    }
    downSum_ = add(downSum_, down);
    gyroSum_ = add(gyroSum_, sample.gyroRadPerSec);
    ++calibration_.accepted;
    if (++calibration_.consecutive == calibrationSamples) {
      referenceDown_ = unit(downSum_);
      estimatedDown_ = referenceDown_;
      gyroBias_ = scale(gyroSum_, 1.0f / calibrationSamples);
      cameraRate_ = {};
      calibrating_ = false;
      calibrated_ = true;
    }
    return;
  }

  if (!calibrated_) {
    return;
  }
  if (!continuous) {
    // After losing the gyro history, initialize tilt from a trustworthy gravity sample only.
    if (gravityPlausible) {
      estimatedDown_ = scale(sample.accelerationG, -1.0f / accelG);
    } else {
      haveImu_ = false;
      return;
    }
  }
  // Propagate the down vector with the bias-corrected gyro and blend in gravity to limit drift.
  cameraRate_ = add(sample.gyroRadPerSec, scale(gyroBias_, -1.0f));
  const float dt = continuous ? elapsedUs * 1.0e-6f : 0.0f;
  estimatedDown_ = unit(add(estimatedDown_, scale(cross(estimatedDown_, cameraRate_), dt)));
  if (gravityPlausible) {
    const float correction = dt / (0.4f + dt);
    estimatedDown_ = unit(add(scale(estimatedDown_, 1.0f - correction),
                              scale(sample.accelerationG, -correction / accelG)));
  }
}

// --- Servo Feedback & Arming Lifecycle ---
// A usable encoder sample updates position, velocity, and their shared timestamp.
void Controller::sampleServo(std::size_t axis, int ticks, int signedTicksPerSec, std::uint32_t nowUs) {
  if (ticks >= 0 && ticks <= maxEncoder) {
    position_[axis] = encoderToPosition(config_.axes[axis], ticks);
    velocity_[axis] = encoderToVelocity(config_.axes[axis], signedTicksPerSec);
    lastPositionUs_[axis] = nowUs;
    havePosition_[axis] = true;
  }
}

void Controller::invalidateServo(std::size_t axis) { havePosition_[axis] = false; }

// Start from the measured joint positions so enabling torque can hold the current pose.
const char* Controller::prepareArm(std::uint32_t nowUs) {
  if (!validConfig(config_) || !config_.travelVerified) {
    return "verify axis calibration and travel in board_config.hpp";
  }
  if (!calibrated_) {
    return "calibrate with the camera level and stationary";
  }
  const auto problem = staleFeedback(nowUs);
  if (problem != Fault::None) {
    return faultName(problem);
  }
  target_ = position_;
  return nullptr;
}

// Ramp in the leveling correction and clear PID history on every arm.
void Controller::activate(std::uint32_t nowUs) {
  state_ = State::Armed;
  fault_ = Fault::None;
  lastTargetUs_ = nowUs;
  gainRamp_ = 0.0f;
  speedPid_ = {};
  speedReference_ = {};
  speedLimit_ = {};
}

void Controller::disarm() {
  calibrating_ = false;
  if (state_ != State::Fault) {
    state_ = State::Disarmed;
  }
}

// Loss of IMU feedback requires a new reference before the controller can arm again.
void Controller::latchFault(Fault fault) {
  if (state_ != State::Fault) {
    fault_ = fault; // DBG: Preserves the first fault reason until recover/clearFault.
  }
  state_ = State::Fault;
  calibrating_ = false;
  if (fault == Fault::ImuStale) {
    calibrated_ = false;
  }
}

void Controller::noteInvalidCalibrationSample() {
  if (calibrating_) {
    ++calibration_.invalidSamples;
    calibration_.lastRejection = "invalid_sample";
  }
}

void Controller::clearFault() {
  if (state_ == State::Fault) {
    state_ = State::Disarmed;
    fault_ = Fault::None;
  }
}

// --- Feedback Freshness & Travel Checks ---
void Controller::expireFeedback(std::uint32_t nowUs) {
  // Once a sample expires, a complete micros() rollover must not make it fresh again.
  if (!imuFresh(nowUs)) {
    haveImu_ = false;
  }
  for (std::size_t axis = 0; axis < axisCount; ++axis) {
    if (!servoFresh(axis, nowUs)) {
      havePosition_[axis] = false;
    }
  }
}

bool Controller::imuFresh(std::uint32_t nowUs) const {
  return haveImu_ && nowUs - lastImuUs_ <= maxImuAgeUs;
}

bool Controller::servoFresh(std::size_t axis, std::uint32_t nowUs) const {
  return havePosition_[axis] && nowUs - lastPositionUs_[axis] <= maxServoAgeUs;
}

bool Controller::servoInTravel(std::size_t axis) const {
  return havePosition_[axis] && withinTravel(config_.axes[axis], position_[axis]);
}

// Unsigned timestamp differences keep the age checks valid across micros() rollover.
Fault Controller::staleFeedback(std::uint32_t nowUs) const {
  if (!imuFresh(nowUs)) {
    return Fault::ImuStale;
  }
  for (std::size_t axis = 0; axis < axisCount; ++axis) {
    if (!servoFresh(axis, nowUs)) {
      return axis == 0 ? Fault::OuterStale : Fault::InnerStale;
    }
    if (!servoInTravel(axis)) {
      return axis == 0 ? Fault::OuterOutsideTravel : Fault::InnerOutsideTravel;
    }
  }
  return Fault::None;
}

// --- Target Generation & Velocity PID ---
bool Controller::updateTargets(std::uint32_t nowUs) {
  if (state_ != State::Armed) {
    return false;
  }
  const auto problem = staleFeedback(nowUs);
  if (problem != Fault::None) {
    latchFault(problem); // DBG: Fault tripped inside control tick; targets are NOT updated.
    return false;
  }

  // The cross product gives a tilt correction in camera coordinates.
  const auto correction = cross(referenceDown_, estimatedDown_);
  const float pitch = position_[1];
  // Express the outer X axis in the camera frame after the inner Y rotation.
  const std::array<Vector3, axisCount> axes{{{std::cos(pitch), 0.0f, std::sin(pitch)}, {0.0f, 1.0f, 0.0f}}};
  // Bound the elapsed time used for target slew so a late cycle cannot make a large jump.
  const float dt = std::min(0.04f, (nowUs - lastTargetUs_) * 1.0e-6f);
  const float slew = config_.maxSpeedRadPerSec * dt;
  gainRamp_ = std::min(1.0f, gainRamp_ + dt);
  for (std::size_t axis = 0; axis < axisCount; ++axis) {
    // Project tilt and angular rate onto the joint axis, then enforce slew and travel limits.
    const float delta = config_.positionGain * dot(correction, axes[axis]) -
                        config_.rateGainSec * dot(cameraRate_, axes[axis]);
    const float desired = position_[axis] + gainRamp_ * delta;
    const float limited = std::max(target_[axis] - slew, std::min(target_[axis] + slew, desired));
    target_[axis] = std::max(config_.axes[axis].lowerRad, std::min(config_.axes[axis].upperRad, limited));
    updateVelocity(axis);
  }
  lastTargetUs_ = nowUs;
  return true;
}

void Controller::updateVelocity(std::size_t axis) {
  auto& pid = speedPid_[axis];
  const auto& gains = config_.axes[axis].velocityPid;
  const float remaining = target_[axis] - position_[axis];
  // Within one encoder step, clear the PID history and send the minimum nonzero speed.
  if (std::abs(remaining) < encoderStepRad) {
    pid = {};
    speedReference_[axis] = 0.0f;
    speedLimit_[axis] = encoderStepRad;
    return;
  }

  const int direction = remaining > 0.0f ? 1 : -1;
  const float maxSpeed = config_.maxSpeedRadPerSec;
  // Slow the reference near the target and treat motion toward it as positive for the PID.
  const float reference = std::min(maxSpeed, std::abs(remaining) / 0.2f);
  const float measured = direction * velocity_[axis];
  const float error = reference - measured;
  speedReference_[axis] = direction * reference;

  // Clear history on reversal and update the integral and derivative only on fresh feedback.
  if (pid.direction != direction) {
    pid = {};
    pid.direction = direction;
    pid.lastSampleUs = lastPositionUs_[axis];
    pid.previousSpeed = measured;
  } else if (pid.lastSampleUs != lastPositionUs_[axis]) {
    const float dt = (lastPositionUs_[axis] - pid.lastSampleUs) * 1.0e-6f;
    // Derivative on measured velocity avoids a kick when the position target changes.
    pid.derivative += dt / (0.08f + dt) * ((measured - pid.previousSpeed) / dt - pid.derivative);
    const float integral = std::max(-maxSpeed, std::min(maxSpeed, pid.integral + gains.ki * error * dt));
    const float candidate = reference + gains.kp * error + integral - gains.kd * pid.derivative;
    // Accept the integral if the output is within bounds or the error helps it leave saturation.
    if ((candidate <= maxSpeed || error < 0.0f) && (candidate >= encoderStepRad || error > 0.0f)) {
      pid.integral = integral;
    }
    pid.previousSpeed = measured;
    pid.lastSampleUs = lastPositionUs_[axis];
  }
  const float demand = reference + gains.kp * error + pid.integral - gains.kd * pid.derivative;
  speedLimit_[axis] = std::max(encoderStepRad, std::min(maxSpeed, demand));
}

// Convert the gravity estimate to relative roll and pitch for telemetry.
JointAngles Controller::cameraTilt() const {
  if (!calibrated_) {
    return {{NAN, NAN}};
  }
  const auto roll = [](Vector3 v) { return std::atan2(-v.y, -v.z); };
  const auto pitch = [](Vector3 v) { return std::atan2(v.x, std::hypot(v.y, v.z)); };
  return {{std::remainder(roll(estimatedDown_) - roll(referenceDown_), twoPi),
           pitch(estimatedDown_) - pitch(referenceDown_)}};
}

}  // namespace gimbal

// The controller turns cradle motion and encoder feedback into bounded position commands.
// Collect stationary IMU samples to establish the reference pose and gyro bias
// Track camera tilt with the gyro and accelerometer
// IF armed
//   Reject stale samples or encoder feedback outside travel
//   FOR EACH axis
//     Apply tilt correction and rate damping to the measured position
//     Limit the target by slew rate and joint travel
//     Use the velocity PID to set the STS speed limit
