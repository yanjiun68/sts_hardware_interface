#pragma once

// =============================================================================
// gimbal.hpp
// Purpose: Hardware-independent two-axis gimbal leveling controller, unit
//          conversions, configuration types, and calibration diagnostics.
// Notes:   No Arduino/Wire/UART dependencies; tested natively on the host.
// =============================================================================

#include <array>
#include <cstddef>
#include <cstdint>

namespace gimbal {

// --- Physical & Timing Constants ---
constexpr std::size_t axisCount = 2;
constexpr int maxEncoder = 4095;
constexpr std::uint32_t maxImuAgeUs = 50000;
constexpr std::uint32_t maxServoAgeUs = 100000;
constexpr unsigned calibrationSamples = 200;
constexpr float twoPi = 6.28318530718f;

// --- Data Types & Configuration ---
// Per-axis values are ordered outer roll, then inner pitch.
using JointAngles = std::array<float, axisCount>;

struct Vector3 {
  float x, y, z;
};

struct ImuSample {
  // Controller inputs express both vectors in the camera frame.
  Vector3 accelerationG;
  Vector3 gyroRadPerSec;
};

struct VelocityGains {
  float kp;
  float ki;
  float kd;
};

// Each servo has its own encoder zero, sign convention, travel limits, and speed gains.
struct AxisConfig {
  std::uint8_t id;
  int center;
  int encoderDirection;
  float lowerRad;
  float upperRad;
  VelocityGains velocityPid;
};

// The outer leveling loop uses tilt error and angular-rate damping.
struct Config {
  std::array<AxisConfig, axisCount> axes;
  bool travelVerified;
  float positionGain;
  float rateGainSec;
  float maxSpeedRadPerSec;
};

// --- Validation & Unit Conversions ---
// Configuration checks and conversions shared by the controller and hardware adapters.
bool validConfig(const Config& config);
bool validMount(const std::array<int, 3>& mount);
Vector3 toCameraFrame(Vector3 sensor, const std::array<int, 3>& mount);
int positionToEncoder(const AxisConfig& axis, float radians);
float encoderToPosition(const AxisConfig& axis, int ticks);
int speedToEncoder(float radiansPerSec);
float encoderToVelocity(const AxisConfig& axis, int signedTicksPerSec);

// --- Controller State & Fault Types ---
// State gates target updates. Fault records the reason stabilization stopped.
enum class State { Disarmed, Armed, Fault };
enum class Fault {
  None, ImuStale, OuterStale, InnerStale, OuterOutsideTravel, InnerOutsideTravel,
  CalibrationTimeout, ArmingFailed, TorqueOffUnconfirmed,
};

const char* stateName(State state);
const char* faultName(Fault fault);

// Counters and last rejection reason surfaced by `diag calibration`.
struct CalibrationDiagnostics {
  unsigned consecutive = 0;
  unsigned accepted = 0, gravityRejects = 0, gyroRejects = 0;
  unsigned timingResets = 0, orientationResets = 0, invalidSamples = 0;
  float accelerationG = 0.0f, gyroRadSec = 0.0f;
  const char* lastRejection = "none";
};

// --- Leveling Controller ---
// Hardware-independent leveling controller. The caller supplies timestamps and owns the buses.
class Controller {
public:
  // Keep the supplied configuration alive for the lifetime of the controller.
  explicit Controller(const Config& config);

  // Start sampling a stationary reference pose and estimating gyro bias.
  bool beginCalibration();
  void sampleImu(const ImuSample& sample, std::uint32_t nowUs);
  void sampleServo(std::size_t axis, int ticks, int signedTicksPerSec, std::uint32_t nowUs);
  void invalidateServo(std::size_t axis);

  // Seed goals from current encoder positions. Return an explanation if arming checks fail.
  const char* prepareArm(std::uint32_t nowUs);
  // The caller activates the controller after verifying torque enable on both servos.
  void activate(std::uint32_t nowUs);
  void disarm();
  void latchFault(Fault fault);
  void clearFault();
  void expireFeedback(std::uint32_t nowUs);
  bool imuFresh(std::uint32_t nowUs) const;
  bool servoFresh(std::size_t axis, std::uint32_t nowUs) const;
  bool servoInTravel(std::size_t axis) const;
  void noteInvalidCalibrationSample();
  const CalibrationDiagnostics& calibration() const { return calibration_; }
  Fault staleFeedback(std::uint32_t nowUs) const;
  // Recompute position and speed commands. A false result means to skip the servo write.
  bool updateTargets(std::uint32_t nowUs);

  State state() const { return state_; }
  Fault fault() const { return fault_; }
  bool calibrating() const { return calibrating_; }
  bool calibrated() const { return calibrated_; }
  // Position and tilt are in radians. Velocity, reference, and speed limit are in rad/s.
  JointAngles position() const { return position_; }
  JointAngles velocity() const { return velocity_; }
  JointAngles target() const { return target_; }
  // The speed reference is signed in joint coordinates.
  JointAngles speedReference() const { return speedReference_; }
  JointAngles speedLimit() const { return speedLimit_; }
  // Tilt is relative to the calibrated pose and is unavailable until calibration completes.
  JointAngles cameraTilt() const;

private:
  // Velocity history is tracked in the current direction of travel for each joint.
  struct VelocityPid {
    int direction = 0;
    std::uint32_t lastSampleUs = 0;
    float previousSpeed = 0.0f;
    float integral = 0.0f;
    float derivative = 0.0f;
  };
  void updateVelocity(std::size_t axis);

  const Config& config_;
  State state_ = State::Disarmed;
  Fault fault_ = Fault::None;
  bool calibrating_ = false;
  bool calibrated_ = false;
  bool haveImu_ = false;
  std::uint32_t lastImuUs_ = 0;
  std::uint32_t lastTargetUs_ = 0;
  float gainRamp_ = 0.0f;
  std::array<bool, axisCount> havePosition_{};
  std::array<std::uint32_t, axisCount> lastPositionUs_{};
  JointAngles position_{};
  JointAngles velocity_{};
  JointAngles target_{};
  JointAngles speedReference_{};
  JointAngles speedLimit_{};
  std::array<VelocityPid, axisCount> speedPid_{};

  // Keep stationary calibration accumulators separate from the live gravity estimate.
  CalibrationDiagnostics calibration_;
  Vector3 firstDown_{};
  Vector3 downSum_{};
  Vector3 gyroSum_{};
  Vector3 referenceDown_{};
  Vector3 estimatedDown_{};
  Vector3 gyroBias_{};
  Vector3 cameraRate_{};
};

}  // namespace gimbal

// The controller tracks calibration, feedback freshness, and per-axis targets.
// Calibrate the reference pose and gyro bias
// Accept IMU and encoder samples
// IF armed and feedback is valid
//   Update each joint position target and STS speed limit
