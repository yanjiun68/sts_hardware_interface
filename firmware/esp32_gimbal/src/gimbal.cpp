#include "gimbal.hpp"

#include <algorithm>
#include <cmath>

namespace gimbal {
namespace {

constexpr float encoderStepRad = twoPi / 4096.0f;
constexpr float encoderTravelTolerance = 2.0f * encoderStepRad;
constexpr std::uint32_t maxImuAgeUs = 50000;
constexpr std::uint32_t maxServoAgeUs = 100000;
constexpr unsigned calibrationSamples = 200;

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

Controller::Controller(const Config& config) : config_(config) {}

bool Controller::beginCalibration() {
  if (state_ == State::Armed) {
    return false;
  }
  calibrating_ = true;
  calibrated_ = false;
  haveImu_ = false;
  calibrationCount_ = 0;
  return true;
}

void Controller::sampleImu(const ImuSample& sample, std::uint32_t nowUs) {
  const float accelG = std::sqrt(dot(sample.accelerationG, sample.accelerationG));
  const float rateSquared = dot(sample.gyroRadPerSec, sample.gyroRadPerSec);
  if (!std::isfinite(accelG) || !std::isfinite(rateSquared)) {
    return;
  }
  const std::uint32_t elapsedUs = nowUs - lastImuUs_;
  const bool continuous = haveImu_ && elapsedUs <= maxImuAgeUs;
  lastImuUs_ = nowUs;
  haveImu_ = true;
  const bool gravityPlausible = accelG >= 0.90f && accelG <= 1.10f;

  if (calibrating_) {
    if (!gravityPlausible || rateSquared > 0.08f * 0.08f) {
      calibrationCount_ = 0;
      return;
    }
    const auto down = scale(sample.accelerationG, -1.0f / accelG);
    if (!continuous || (calibrationCount_ > 0 && dot(down, firstDown_) < 0.9986f)) {
      calibrationCount_ = 0;
    }
    if (calibrationCount_ == 0) {
      firstDown_ = down;
      downSum_ = {};
      gyroSum_ = {};
    }
    downSum_ = add(downSum_, down);
    gyroSum_ = add(gyroSum_, sample.gyroRadPerSec);
    if (++calibrationCount_ == calibrationSamples) {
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
  cameraRate_ = add(sample.gyroRadPerSec, scale(gyroBias_, -1.0f));
  const float dt = continuous ? elapsedUs * 1.0e-6f : 0.0f;
  estimatedDown_ = unit(add(estimatedDown_, scale(cross(estimatedDown_, cameraRate_), dt)));
  if (gravityPlausible) {
    const float correction = dt / (0.4f + dt);
    estimatedDown_ = unit(add(scale(estimatedDown_, 1.0f - correction),
                              scale(sample.accelerationG, -correction / accelG)));
  }
}

void Controller::sampleServo(std::size_t axis, int ticks, int signedTicksPerSec, std::uint32_t nowUs) {
  if (ticks >= 0 && ticks <= maxEncoder) {
    position_[axis] = encoderToPosition(config_.axes[axis], ticks);
    velocity_[axis] = encoderToVelocity(config_.axes[axis], signedTicksPerSec);
    lastPositionUs_[axis] = nowUs;
    havePosition_[axis] = true;
  }
}

void Controller::invalidateServo(std::size_t axis) { havePosition_[axis] = false; }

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

void Controller::latchFault(Fault fault) {
  state_ = State::Fault;
  fault_ = fault;
  calibrating_ = false;
  if (fault == Fault::ImuStale) {
    calibrated_ = false;
  }
}

Fault Controller::staleFeedback(std::uint32_t nowUs) const {
  if (!haveImu_ || nowUs - lastImuUs_ > maxImuAgeUs) {
    return Fault::ImuStale;
  }
  for (std::size_t axis = 0; axis < axisCount; ++axis) {
    if (!havePosition_[axis] || nowUs - lastPositionUs_[axis] > maxServoAgeUs) {
      return axis == 0 ? Fault::OuterStale : Fault::InnerStale;
    }
    if (!withinTravel(config_.axes[axis], position_[axis])) {
      return axis == 0 ? Fault::OuterOutsideTravel : Fault::InnerOutsideTravel;
    }
  }
  return Fault::None;
}

bool Controller::updateTargets(std::uint32_t nowUs) {
  if (state_ != State::Armed) {
    return false;
  }
  const auto problem = staleFeedback(nowUs);
  if (problem != Fault::None) {
    latchFault(problem);
    return false;
  }

  const auto correction = cross(referenceDown_, estimatedDown_);
  const float pitch = position_[1];
  // Express the outer X axis in the camera frame after the inner Y rotation.
  const std::array<Vector3, axisCount> axes{{{std::cos(pitch), 0.0f, std::sin(pitch)}, {0.0f, 1.0f, 0.0f}}};
  const float dt = std::min(0.04f, (nowUs - lastTargetUs_) * 1.0e-6f);
  const float slew = config_.maxSpeedRadPerSec * dt;
  gainRamp_ = std::min(1.0f, gainRamp_ + dt);
  for (std::size_t axis = 0; axis < axisCount; ++axis) {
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
  if (std::abs(remaining) < encoderStepRad) {
    pid = {};
    speedReference_[axis] = 0.0f;
    speedLimit_[axis] = encoderStepRad;
    return;
  }

  const int direction = remaining > 0.0f ? 1 : -1;
  const float maxSpeed = config_.maxSpeedRadPerSec;
  const float reference = std::min(maxSpeed, std::abs(remaining) / 0.2f);
  const float measured = direction * velocity_[axis];
  const float error = reference - measured;
  speedReference_[axis] = direction * reference;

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
    if ((candidate <= maxSpeed || error < 0.0f) && (candidate >= encoderStepRad || error > 0.0f)) {
      pid.integral = integral;
    }
    pid.previousSpeed = measured;
    pid.lastSampleUs = lastPositionUs_[axis];
  }
  const float demand = reference + gains.kp * error + pid.integral - gains.kd * pid.derivative;
  speedLimit_[axis] = std::max(encoderStepRad, std::min(maxSpeed, demand));
}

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
