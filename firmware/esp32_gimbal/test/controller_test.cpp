#include "board_config.hpp"
#include "gimbal.hpp"

#include <cassert>
#include <cmath>
#include <cstdint>
#include <limits>

namespace {

using gimbal::Fault;
using gimbal::State;

// Copy the real board settings and simulate physical travel verification for host tests.
gimbal::Config verifiedConfig() {
  auto config = board::control;
  config.travelVerified = true;
  return config;
}

constexpr float sampleTime = 0.005f;
constexpr std::uint32_t sampleTimeUs = 5000;
constexpr gimbal::ImuSample level{{0, 0, 1}, {0, 0, 0}};

// Step a synthetic clock and feed camera-frame IMU and quantized encoder readings.
struct Bench {
  gimbal::Config config = verifiedConfig();
  gimbal::Controller controller{config};
  std::uint32_t now = 0;

  void step(gimbal::ImuSample imu = level, float outer = 0.0f, float inner = 0.0f) {
    now += sampleTimeUs;
    controller.sampleImu(imu, now);
    controller.sampleServo(0, gimbal::positionToEncoder(config.axes[0], outer), 0, now);
    controller.sampleServo(1, gimbal::positionToEncoder(config.axes[1], inner), 0, now);
  }

  void calibrate() {
    assert(controller.beginCalibration());
    for (int i = 0; i < 200; ++i) {
      step({{0, 0, 1}, {0.01f, -0.01f, 0.0f}});
    }
    assert(controller.calibrated());
  }

  void arm(float outer = 0.0f, float inner = 0.0f) {
    step(level, outer, inner);
    assert(controller.prepareArm(now) == nullptr);
    controller.activate(now);
  }
};

// Exercise configuration validation, mounting transforms, encoder direction, and clamping.
void configAndEncoder() {
  const auto config = verifiedConfig();
  const auto& axis = config.axes[0];
  assert(gimbal::validConfig(config));
  assert(gimbal::positionToEncoder(axis, 0.1f) < axis.center);
  assert(gimbal::positionToEncoder(axis, 10.0f) == gimbal::positionToEncoder(axis, axis.upperRad));
  assert(std::abs(gimbal::encoderToPosition(axis, gimbal::positionToEncoder(axis, -0.1f)) + 0.1f) < 0.001f);
  assert(gimbal::speedToEncoder(0.25f) > 0);
  assert(gimbal::encoderToVelocity(axis, 100) < 0.0f);
  assert(gimbal::encoderToVelocity(axis, -100) > 0.0f);
  auto duplicate = config;
  duplicate.axes[1].id = axis.id;
  assert(!gimbal::validConfig(duplicate));
  auto outOfRange = config;
  outOfRange.axes[0].upperRad = 4.0f;
  assert(!gimbal::validConfig(outOfRange));
  assert(gimbal::validMount({{2, -1, 3}}));
  assert(!gimbal::validMount({{2, 1, 3}}));
  assert(!gimbal::validMount({{1, 1, 3}}));
  const auto mapped = gimbal::toCameraFrame({3, 5, 7}, {{2, -1, 3}});
  assert(mapped.x == 5 && mapped.y == -3 && mapped.z == 7);
}

// Check that arming needs calibration and fresh feedback, then verify the initial hold pose.
void armChecksAndInitialPose() {
  Bench bench;
  assert(bench.controller.prepareArm(bench.now));
  assert(!bench.controller.updateTargets(bench.now));
  bench.calibrate();
  bench.config.travelVerified = false;
  assert(bench.controller.prepareArm(bench.now));
  bench.config.travelVerified = true;
  bench.controller.invalidateServo(1);
  assert(bench.controller.prepareArm(bench.now));

  bench.arm(0.07f, -0.04f);
  const auto actual = bench.controller.position();
  assert(bench.controller.target() == actual);
  assert(!bench.controller.beginCalibration());
  bench.controller.disarm();
  assert(!bench.controller.updateTargets(bench.now));
}

// Inject motion near the end of calibration so a single stationary sample cannot complete it.
void movementRestartsCalibration() {
  Bench bench;
  assert(bench.controller.beginCalibration());
  for (int i = 0; i < 199; ++i) {
    bench.step();
  }
  bench.step({{0, 0, 1}, {0.2f, 0, 0}});
  bench.step();
  assert(bench.controller.calibrating() && !bench.controller.calibrated());
  bench.controller.disarm();
  assert(!bench.controller.calibrating() && !bench.controller.calibrated());
}

void tiltCorrections(bool pitch) {
  Bench bench;
  bench.calibrate();
  bench.arm();
  float angle = 0.0f;
  // Simulate a moving base with the servo encoder positions held at zero.
  for (int i = 1; i <= 120; ++i) {
    angle += 0.3f * sampleTime;
    const float sine = std::sin(angle);
    const float cosine = std::cos(angle);
    bench.step(pitch ? gimbal::ImuSample{{-sine, 0, cosine}, {0.01f, 0.29f, 0}}
                     : gimbal::ImuSample{{0, sine, cosine}, {0.31f, -0.01f, 0}});
    // Match the firmware's one target update per four IMU samples.
    if (i % 4 == 0) {
      const auto previous = bench.controller.target();
      assert(bench.controller.updateTargets(bench.now));
      const auto next = bench.controller.target();
      for (std::size_t axis = 0; axis < gimbal::axisCount; ++axis) {
        assert(std::abs(next[axis] - previous[axis]) <= bench.config.maxSpeedRadPerSec * 0.02f + 1e-6f);
        assert(next[axis] >= bench.config.axes[axis].lowerRad && next[axis] <= bench.config.axes[axis].upperRad);
      }
    }
  }
  const int disturbed = pitch ? 1 : 0;
  const int steady = 1 - disturbed;
  assert(std::abs(bench.controller.cameraTilt()[disturbed] - angle) < 0.02f);
  assert(bench.controller.target()[disturbed] < -0.02f);
  assert(std::abs(bench.controller.target()[steady]) < 0.005f);
}

// Reject an implausible gravity sample, then drive the roll target to its configured upper bound.
void accelerationAndSaturation() {
  Bench bench;
  const float nearUpperLimit = bench.config.axes[0].upperRad - 0.02f;
  bench.calibrate();
  bench.arm(nearUpperLimit);
  for (int i = 0; i < 100; ++i) {
    bench.step({{0.9f, 0, 1}, {0.01f, -0.01f, 0}}, nearUpperLimit);
  }
  assert(std::abs(bench.controller.cameraTilt()[1]) < 0.001f);

  const float angle = -0.25f;
  for (int i = 1; i <= 400; ++i) {
    bench.step({{0, std::sin(angle), std::cos(angle)}, {0.01f, -0.01f, 0}}, nearUpperLimit);
    if (i % 4 == 0) {
      assert(bench.controller.updateTargets(bench.now));
    }
  }
  assert(bench.controller.target()[0] == bench.config.axes[0].upperRad);
}

// Compare the speed limits for a stalled encoder and an encoder moving toward the target.
void velocityPidUsesMeasuredMotion() {
  Bench bench;
  bench.calibrate();
  bench.arm();
  constexpr float angle = 0.07f;
  const gimbal::ImuSample tilted{{0, std::sin(angle), std::cos(angle)}, {0.01f, -0.01f, 0}};
  for (int i = 1; i <= 400; ++i) {
    bench.step(tilted);
    if (i % 4 == 0) {
      assert(bench.controller.updateTargets(bench.now));
    }
  }
  const float speedAtRest = bench.controller.speedLimit()[0];
  assert(bench.controller.speedReference()[0] < 0.0f);
  assert(speedAtRest > std::abs(bench.controller.speedReference()[0]));
  assert(speedAtRest <= bench.config.maxSpeedRadPerSec);

  // A positive raw speed is motion toward the negative roll target in this model.
  for (int i = 0; i < 4; ++i) {
    bench.step(tilted);
    bench.controller.sampleServo(0, bench.config.axes[0].center, 200, bench.now);
  }
  assert(bench.controller.updateTargets(bench.now));
  assert(bench.controller.speedLimit()[0] < speedAtRest);
  assert(gimbal::speedToEncoder(bench.controller.speedLimit()[0]) >= 1);

  bench.controller.disarm();
  bench.arm();
  assert(bench.controller.speedLimit()[0] == 0.0f);
}

// Exercise stale feedback, out-of-travel feedback, and explicit recovery between faults.
void limitsAndFaults() {
  Bench bench;
  // Exercise the ESP32 micros() counter wrapping while collecting samples.
  bench.now = std::numeric_limits<std::uint32_t>::max() - 500000;
  bench.calibrate();
  bench.arm();
  for (int i = 0; i < 21; ++i) {
    bench.now += sampleTimeUs;
    bench.controller.sampleImu(level, bench.now);
    bench.controller.sampleServo(0, bench.config.axes[0].center, 0, bench.now);
  }
  assert(!bench.controller.updateTargets(bench.now));
  assert(bench.controller.state() == State::Fault);
  assert(bench.controller.fault() == Fault::InnerStale);
  bench.step();
  assert(!bench.controller.updateTargets(bench.now)); // Reconnecting does not resume motion.
  bench.arm();

  bench.controller.sampleServo(0, 0, 0, bench.now);
  assert(!bench.controller.updateTargets(bench.now));
  assert(bench.controller.fault() == Fault::OuterOutsideTravel);
  bench.arm();

  bench.now += 51000;
  bench.controller.sampleServo(0, bench.config.axes[0].center, 0, bench.now);
  bench.controller.sampleServo(1, bench.config.axes[1].center, 0, bench.now);
  assert(!bench.controller.updateTargets(bench.now));
  assert(bench.controller.fault() == Fault::ImuStale);
  assert(!bench.controller.calibrated());
}

}  // namespace

int main() {
  configAndEncoder();
  armChecksAndInitialPose();
  movementRestartsCalibration();
  tiltCorrections(false);
  tiltCorrections(true);
  accelerationAndSaturation();
  velocityPidUsesMeasuredMotion();
  limitsAndFaults();
}

// The host tests exercise controller behavior using a synthetic clock and feedback.
// Validate the board configuration and encoder conversions
// Simulate calibration, arming, and roll and pitch disturbances
// Check target bounds and the velocity PID response
// Inject feedback faults and check that target updates stop
