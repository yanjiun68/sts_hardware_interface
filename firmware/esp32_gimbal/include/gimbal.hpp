#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace gimbal {

constexpr std::size_t axisCount = 2;
constexpr int maxEncoder = 4095;
constexpr float twoPi = 6.28318530718f;

using JointAngles = std::array<float, axisCount>;

struct Vector3 {
  float x, y, z;
};

struct ImuSample {
  Vector3 accelerationG;
  Vector3 gyroRadPerSec;
};

struct VelocityGains {
  float kp;
  float ki;
  float kd;
};

struct AxisConfig {
  std::uint8_t id;
  int center;
  int encoderDirection;
  float lowerRad;
  float upperRad;
  VelocityGains velocityPid;
};

struct Config {
  std::array<AxisConfig, axisCount> axes;
  bool travelVerified;
  float positionGain;
  float rateGainSec;
  float maxSpeedRadPerSec;
};

bool validConfig(const Config& config);
bool validMount(const std::array<int, 3>& mount);
Vector3 toCameraFrame(Vector3 sensor, const std::array<int, 3>& mount);
int positionToEncoder(const AxisConfig& axis, float radians);
float encoderToPosition(const AxisConfig& axis, int ticks);
int speedToEncoder(float radiansPerSec);
float encoderToVelocity(const AxisConfig& axis, int signedTicksPerSec);

enum class State { Disarmed, Armed, Fault };
enum class Fault {
  None, ImuStale, OuterStale, InnerStale, OuterOutsideTravel, InnerOutsideTravel,
  CalibrationTimeout, ArmingFailed, TorqueOffUnconfirmed,
};

const char* stateName(State state);
const char* faultName(Fault fault);

class Controller {
public:
  explicit Controller(const Config& config);

  bool beginCalibration();
  void sampleImu(const ImuSample& sample, std::uint32_t nowUs);
  void sampleServo(std::size_t axis, int ticks, int signedTicksPerSec, std::uint32_t nowUs);
  void invalidateServo(std::size_t axis);

  const char* prepareArm(std::uint32_t nowUs);
  void activate(std::uint32_t nowUs);
  void disarm();
  void latchFault(Fault fault);
  Fault staleFeedback(std::uint32_t nowUs) const;
  bool updateTargets(std::uint32_t nowUs);

  State state() const { return state_; }
  Fault fault() const { return fault_; }
  bool calibrating() const { return calibrating_; }
  bool calibrated() const { return calibrated_; }
  JointAngles position() const { return position_; }
  JointAngles velocity() const { return velocity_; }
  JointAngles target() const { return target_; }
  JointAngles speedReference() const { return speedReference_; }
  JointAngles speedLimit() const { return speedLimit_; }
  JointAngles cameraTilt() const;

private:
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

  unsigned calibrationCount_ = 0;
  Vector3 firstDown_{};
  Vector3 downSum_{};
  Vector3 gyroSum_{};
  Vector3 referenceDown_{};
  Vector3 estimatedDown_{};
  Vector3 gyroBias_{};
  Vector3 cameraRate_{};
};

}  // namespace gimbal
