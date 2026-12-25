// =============================================================================
// main.cpp
// Purpose: Main ESP32 gimbal firmware (PlatformIO env: esp32dev). Coordinates
//          MPU6050 polling, STS servo bus polling, non-blocking arming/recovery
//          sequences, USB serial CLI/diagnostics, CSV telemetry, and arm button.
// Notes:   Use `help` and `diag <page>` over 115200 baud serial for debugging.
// =============================================================================

#include "arm_sequence.hpp"
#include "board_config.hpp"
#include "devices.hpp"
#include "SMS_STS.h"

#include <algorithm>
#include <cstdarg>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdlib>

namespace {

using gimbal::Fault;
using gimbal::State;

// --- Scheduler Periods & Hardware Instances ---
// Poll data-ready faster than the 200 Hz sensor clock so phase drift does not skip samples.
constexpr std::uint32_t imuPeriodUs = 2500;
constexpr std::uint32_t servoPollPeriodUs = 10000; // One axis per slot, 50 Hz per axis.
constexpr std::uint32_t targetPeriodUs = 20000;
constexpr std::uint32_t telemetryPeriodUs = 100000;
constexpr std::uint32_t calibrationTimeoutUs = 10000000;

HardwareSerial servoSerial(1);
StsBus servos(servoSerial);
Mpu6050 imu(board::imuAddress);
gimbal::Controller controller(board::control);

// --- Runtime State & Diagnostic Metrics ---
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
std::uint32_t calibrationElapsedUs = 0;

using gimbal::ArmStage;
gimbal::ArmSequence sequence;
gimbal::FaultHistory faults;
constexpr std::uint32_t maxArmUs = 300000;
constexpr std::uint32_t observationAgeUs = 250000;
std::uint32_t armStartedUs = 0;
Timing armTotal, loopTime, imuPollTime, targetTime, consoleTime, telemetryTime;
std::array<Timing, static_cast<unsigned>(ArmStage::RollbackInner) + 1> stageTime{};
std::array<Timing, gimbal::axisCount> servoPollTime{};
std::array<std::uint32_t, gimbal::axisCount> lastAxisPoll{};
std::array<int, gimbal::axisCount> stagedTicks{};
std::array<Observation, gimbal::axisCount> servoAngleMin{}, servoAngleMax{};
bool rollingBackForRecovery = false;
bool recoveryOk = false;
std::size_t recoveryAxis = 0;
unsigned scanId = 254; // Above last valid unicast ID means idle.
std::uint32_t diagnosticTxDrops = 0;
std::uint32_t telemetryDrops = 0;

// --- Non-Blocking Console Ring Buffer ---
// Buffer console output and drain only as many bytes as the UART can accept.
char output[2048];
std::size_t outputHead = 0, outputSize = 0;

void say(const char* format, ...) {
  char line[420];
  va_list args;
  va_start(args, format);
  const int length = std::vsnprintf(line, sizeof(line), format, args);
  va_end(args);
  if (length < 0 || length >= static_cast<int>(sizeof(line)) ||
      static_cast<std::size_t>(length) > sizeof(output) - outputSize) {
    ++diagnosticTxDrops; // DBG: Ring buffer full or line >419 bytes; reported in `diag timing`.
    return;
  }
  for (int i = 0; i < length; ++i) {
    output[(outputHead + outputSize++) % sizeof(output)] = line[i];
  }
}

void drainOutput() {
  const auto available = static_cast<std::size_t>(Serial.availableForWrite());
  const auto count = std::min({outputSize, sizeof(output) - outputHead, available});
  if (count != 0) {
    Serial.write(reinterpret_cast<const std::uint8_t*>(output + outputHead), count);
    outputHead = (outputHead + count) % sizeof(output);
    outputSize -= count;
  }
}

// --- Fault, Torque-Off & Safe Stop Helpers ---
void recordFault(Fault fault, ArmStage stage = ArmStage::Idle) {
  if (fault != Fault::None) {
    faults.record(fault, micros(), stage);
    controller.latchFault(fault);
  }
}

const char* torqueName(TorqueState state) {
  switch (state) {
    case TorqueState::DisabledConfirmed: return "DISABLED_CONFIRMED";
    case TorqueState::EnabledConfirmed: return "ENABLED_CONFIRMED";
    default: return "UNKNOWN";
  }
}

bool torqueOff(std::size_t axis) {
  const auto id = board::control.axes[axis].id;
  const bool confirmed = servos.setTorque(id, false);
  const auto& check = servos.diagnostics(axis).torqueCheck;
  say("# servo %u torque off %s write=%s write_status=%d read=%s actual=%d status=%d duration_us=%lu\n",
      id, confirmed ? "confirmed" : "UNKNOWN", busResultName(check.write), check.writeDeviceError,
      busResultName(check.read), check.actual, check.deviceError, static_cast<unsigned long>(check.durationUs));
  return confirmed;
}

void stop(Fault fault) {
  if (controller.calibrating()) {
    calibrationElapsedUs = micros() - calibrationStartedUs;
  }
  const auto interrupted = sequence.busy() && !sequence.rollingBack() ? sequence.stage() : ArmStage::Idle;
  controller.disarm();
  recordFault(fault, interrupted);
  if (rollingBackForRecovery) {
    recoveryOk = false; // DBG: Any stop() during recovery fails the recovery attempt.
  }
  rollingBackForRecovery = false;
  sequence.stop();
  scanId = 254;
}

bool sampleServo(std::size_t axis) {
  int positionTicks = 0, speedTicksPerSec = 0;
  if (!servos.readMotion(board::control.axes[axis].id, positionTicks, speedTicksPerSec)) {
    ++servoMisses[axis];
    return false;
  }
  controller.sampleServo(axis, positionTicks, speedTicksPerSec, micros());
  return true;
}

// --- Calibration, Arming & Recovery Operations ---
void calibrate() {
  if (sequence.busy() || rollingBackForRecovery || scanId <= 253 || controller.state() == State::Armed) {
    say("# wait for the controller to be idle before calibrating\n");
    return;
  }
  controller.beginCalibration();
  // A healthy IMU can calibrate immediately. Reinitialize only a failed or stale device.
  if (!imuReady || !imu.diagnostics().haveSample ||
      micros() - imu.diagnostics().lastSampleUs > gimbal::maxImuAgeUs) {
    imuReady = imu.begin();
  }
  if (!imuReady) {
    recordFault(Fault::ImuStale);
    say("# IMU initialization failed; use diag imu\n");
    return;
  }
  calibrationStartedUs = micros();
  calibrationElapsedUs = 0;
  say("# hold the camera level and still until calibration completes\n");
}

bool imuArmCompatible() {
  return imuReady && imuEligible(imu.identity(), board::imuCompatibilityValidated);
}

void arm() {
  if (sequence.busy() || rollingBackForRecovery || scanId <= 253 || controller.state() == State::Armed) {
    say("# arm refused: already armed or another operation is active\n");
    return;
  }
  if (controller.state() == State::Fault || !configured || !board::control.travelVerified ||
      !imuArmCompatible() || !controller.calibrated() || !controller.imuFresh(micros())) {
    say("# arm refused: use diag arm for all prerequisites; recover an active fault first\n");
    return;
  }
  if (sequence.start()) {
    armStartedUs = micros();
    say("# arming started\n");
  }
}

void recover() {
  if (controller.state() == State::Armed) {
    say("# disarm before recover\n");
    return;
  }
  if (rollingBackForRecovery) {
    say("# recovery already active\n");
    return;
  }
  controller.disarm();
  scanId = 254;
  rollingBackForRecovery = true;
  recoveryOk = true;
  recoveryAxis = 0;
  // Start both checks again even if a previous disarm had completed one leg.
  sequence = {};
  sequence.stop();
  say("# recovery started; verifying both torque registers and fresh encoder feedback\n");
}

bool recheckStaged(std::size_t axis) {
  return sampleServo(axis) && controller.servoInTravel(axis) &&
         servos.diagnostics(axis).encoder.value == stagedTicks[axis];
}

// --- Arming Sequence & Recovery State Machine ---
Fault runArmOperation(ArmStage stage) {
  const auto outer = board::control.axes[0].id;
  const auto inner = board::control.axes[1].id;
  const auto now = micros();
  if (now - armStartedUs > maxArmUs || !imuArmCompatible() || !controller.calibrated()) {
    return Fault::ArmingFailed; // DBG: Exceeded maxArmUs (300 ms) or lost IMU/calibration prerequisite.
  }
  if (!controller.imuFresh(now)) {
    return Fault::ImuStale;
  }
  switch (stage) {
    case ArmStage::DisableOuter: return torqueOff(0) ? Fault::None : Fault::TorqueOffUnconfirmed;
    case ArmStage::DisableInner: return torqueOff(1) ? Fault::None : Fault::TorqueOffUnconfirmed;
    case ArmStage::ReadOuter: return sampleServo(0) ? Fault::None : Fault::OuterStale;
    case ArmStage::ReadInner: return sampleServo(1) ? Fault::None : Fault::InnerStale;
    case ArmStage::Prepare: {
      const auto problem = controller.staleFeedback(now);
      if (problem != Fault::None) {
        return problem;
      }
      return controller.prepareArm(now) ? Fault::ArmingFailed : Fault::None;
    }
    case ArmStage::ModeOuter: return servos.inPositionMode(outer) ? Fault::None : Fault::ArmingFailed;
    case ArmStage::ModeInner: return servos.inPositionMode(inner) ? Fault::None : Fault::ArmingFailed;
    case ArmStage::TargetOuter:
    case ArmStage::TargetInner: {
      const auto axis = stage == ArmStage::TargetOuter ? 0U : 1U;
      const auto& config = board::control.axes[axis];
      const auto target = controller.target()[axis];
      stagedTicks[axis] = gimbal::positionToEncoder(config, target);
      const int speed = gimbal::speedToEncoder(board::control.maxSpeedRadPerSec);
      if (servos.diagnostics(axis).torqueState(micros(), observationAgeUs) != TorqueState::DisabledConfirmed) {
        return Fault::TorqueOffUnconfirmed;
      }
      return servos.stageTarget(config, target, speed, board::servoAcceleration) ?
          Fault::None : Fault::ArmingFailed;
    }
    case ArmStage::VerifyOuter:
    case ArmStage::VerifyInner:
      return recheckStaged(stage == ArmStage::VerifyOuter ? 0 : 1) ? Fault::None : Fault::ArmingFailed;
    case ArmStage::EnableOuter:
    case ArmStage::EnableInner: {
      const auto axis = stage == ArmStage::EnableOuter ? 0U : 1U;
      if (!recheckStaged(axis)) {
        return Fault::ArmingFailed;
      }
      const auto problem = controller.staleFeedback(micros());
      if (problem != Fault::None) {
        return problem;
      }
      if (servos.diagnostics(axis).torqueState(micros(), observationAgeUs) != TorqueState::DisabledConfirmed) {
        return Fault::TorqueOffUnconfirmed;
      }
      return servos.setTorque(board::control.axes[axis].id, true) ? Fault::None : Fault::ArmingFailed;
    }
    case ArmStage::Final: {
      const auto problem = controller.staleFeedback(now);
      if (problem != Fault::None) {
        return problem;
      }
      for (std::size_t axis = 0; axis < gimbal::axisCount; ++axis) {
        if (servos.diagnostics(axis).torqueState(now, observationAgeUs) != TorqueState::EnabledConfirmed) {
          return Fault::ArmingFailed;
        }
      }
      controller.activate(now);
      lastTargetUs = now;
      maxTargetIntervalUs = 0;
      say("# armed\n");
      return Fault::None;
    }
    default: return Fault::ArmingFailed;
  }
}

void stepSequence() {
  if (sequence.busy()) {
    const auto stage = sequence.stage();
    const auto started = micros();
    if (sequence.rollingBack()) {
      const bool off = torqueOff(stage == ArmStage::RollbackOuter ? 0 : 1);
      if (!off) {
        recordFault(Fault::TorqueOffUnconfirmed);
        recoveryOk = false;
      }
      sequence.advance(off);
    } else {
      const auto problem = runArmOperation(stage);
      if (problem != Fault::None) {
        recordFault(problem, stage);
        say("# arming failed at %s: %s (bus=%s); rolling back\n", gimbal::armStageName(stage),
            gimbal::faultName(problem), busResultName(servos.lastResult()));
        armTotal.record(micros() - armStartedUs);
      } else if (stage == ArmStage::Final) {
        armTotal.record(micros() - armStartedUs);
      }
      sequence.advance(problem == Fault::None);
    }
    stageTime[static_cast<unsigned>(stage)].record(micros() - started);
    return;
  }
  if (!rollingBackForRecovery) {
    return;
  }
  if (recoveryAxis < gimbal::axisCount) {
    const auto axis = recoveryAxis++;
    if (!sampleServo(axis)) {
      recordFault(axis == 0 ? Fault::OuterStale : Fault::InnerStale);
      recoveryOk = false;
    } else if (!controller.servoInTravel(axis)) {
      recordFault(axis == 0 ? Fault::OuterOutsideTravel : Fault::InnerOutsideTravel);
      recoveryOk = false;
    }
    return;
  }
  if (recoveryAxis < 2 * gimbal::axisCount) {
    const auto axis = recoveryAxis++ - gimbal::axisCount;
    const int mode = servos.readMode(board::control.axes[axis].id);
    if (mode != 0) {
      recoveryOk = false;
      recordFault(mode >= 0 ? Fault::ArmingFailed : axis == 0 ? Fault::OuterStale : Fault::InnerStale);
      say("# recover blocked: %s position mode readback=%d (expected 0)\n", axis == 0 ? "outer" : "inner", mode);
    }
    return;
  }
  const auto now = micros();
  for (std::size_t axis = 0; axis < gimbal::axisCount; ++axis) {
    recoveryOk &= servos.diagnostics(axis).torqueState(now, observationAgeUs) == TorqueState::DisabledConfirmed;
  }
  if ((faults.active & gimbal::faultBit(Fault::ImuStale)) != 0 && (!imuReady || !controller.imuFresh(now))) {
    recoveryOk = false;
    say("# recover blocked: IMU feedback unavailable; use diag imu and calibrate to reinitialize\n");
  }
  if (recoveryOk) {
    faults.active = 0;
    controller.clearFault();
    say("# recovered to disarmed; explicit arm required\n");
  } else {
    say("# recovery failed; inspect diag fault and diag arm\n");
  }
  rollingBackForRecovery = false;
}

// --- CSV Telemetry Output ---
void printStatus(bool requested = false) {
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
  if (requested && length > 0 && length < static_cast<int>(sizeof(line))) {
    say("%s", line);
    return;
  }
  // Skip this CSV row if it will not fit in the USB transmit buffer immediately.
  if (outputSize == 0 && length > 0 && length < static_cast<int>(sizeof(line)) &&
      Serial.availableForWrite() >= length) {
    Serial.write(reinterpret_cast<const std::uint8_t*>(line), length);
  } else {
    ++telemetryDrops; // DBG: USB TX busy; inspect dropped_csv in `diag timing`.
  }
}

// --- Diagnostic Page Formatters (`diag <page>`) ---
enum class Page { Bus, ServoOuter, ServoInner, Imu, Encoder, Calibration, Timing, Arm, Fault, Count };
unsigned pages = 0;

constexpr unsigned pageBit(Page page) { return 1U << static_cast<unsigned>(page); }
unsigned long us(std::uint32_t value) { return static_cast<unsigned long>(value); }
long age(const Observation& observation, std::uint32_t now) {
  return observation.valid ? static_cast<long>(now - observation.atUs) : -1;
}

const char* check(bool pass) { return pass ? "PASS" : "FAIL"; }
const char* observedCheck(bool observed, bool pass) { return observed ? check(pass) : "UNKNOWN"; }
const char* axisName(std::size_t axis) { return axis == 0 ? "outer" : "inner"; }

void printServo(std::size_t axis, std::uint32_t now) {
  const auto& d = servos.diagnostics(axis);
  const auto& t = d.torqueCheck;
  say("# %s ID %u reads=%lu ok=%lu consecutive_failures=%lu last=%s status=%d "
      "response_age_us=%ld transaction_last_max_us=%lu,%lu\n", axisName(axis), board::control.axes[axis].id,
      us(d.readAttempts), us(d.reads[0]), us(d.consecutiveFailures), busResultName(d.lastResult),
      d.deviceError.valid ? d.deviceError.value : -1,
      d.haveResponse ? static_cast<long>(now - d.lastResponseUs) : -1,
      us(d.latency.last), us(d.latency.maximum));
  for (unsigned i = 1; i < d.reads.size(); ++i) {
    if (d.reads[i] != 0) {
      say("# %s %s=%lu\n", axisName(axis), busResultName(static_cast<BusResult>(i)), us(d.reads[i]));
    }
  }
  say("# %s torque=%s age_us=%ld requested=%d actual=%d write=%s write_status=%d read=%s read_status=%d "
      "verify=%s check_us=%lu mode=%d mode_age_us=%ld\n", axisName(axis),
      torqueName(d.torqueState(now, observationAgeUs)), age(d.torque, now), t.requested, t.actual,
      busResultName(t.write), t.writeDeviceError, busResultName(t.read), t.deviceError,
      busResultName(t.result), us(t.durationUs), d.mode.value, age(d.mode, now));
}

void printImu(std::uint32_t now) {
  const auto& d = imu.diagnostics();
  say("# imu identity=%s raw_id=%d ready=%d alt_allowed=%d alt_validated=%d arm_compatible=%d age_us=%ld\n",
      imuIdentityName(imu.identity()), d.identityByte, imuReady, board::imuAllowNonStandardIdentity,
      board::imuCompatibilityValidated, imuArmCompatible(),
      d.haveSample ? static_cast<long>(now - d.lastSampleUs) : -1);
  say("# imu reads ok=%lu not_ready=%lu i2c_error=%lu invalid=%lu init_failures=%lu register_failures=%lu "
      "failed_register=%d expected=%d actual=%d interval_last_max_us=%lu,%lu transaction_last_max_us=%lu,%lu\n",
      us(d.reads[0]), us(d.reads[1]), us(d.reads[2]), us(d.reads[3]), us(d.initFailures),
      us(d.registerFailures), d.failedRegister, d.expectedRegisterValue, d.actualRegisterValue,
      us(d.sampleInterval.last), us(d.sampleInterval.maximum), us(d.transaction.last), us(d.transaction.maximum));
}

void printArm(std::uint32_t now) {
  const bool configOk = gimbal::validConfig(board::control);
  const bool mountOk = gimbal::validMount(board::imuToCamera);
  const bool noFault = controller.state() != State::Fault;
  const bool idle = !sequence.busy() && !rollingBackForRecovery && scanId > 253 &&
                    controller.state() != State::Armed;
  const bool haveImu = imu.diagnostics().haveSample;
  const bool timingOk = controller.imuFresh(now) && controller.servoFresh(0, now) &&
                        controller.servoFresh(1, now);
  bool ready = configOk && mountOk && board::control.travelVerified && imuArmCompatible() &&
               controller.calibrated() && timingOk && noFault && idle;
  say("# ARM configuration=%s mount=%s travel_verified=%s IMU_identity=%s (%s) compatibility=%s "
      "initialized=%s calibrated=%s imu_fresh=%s fault_clear=%s idle=%s timing_feedback=%s\n",
      check(configOk), check(mountOk), check(board::control.travelVerified),
      observedCheck(imu.identity() != ImuIdentity::Unknown, imu.identity() != ImuIdentity::Unsupported),
      imuIdentityName(imu.identity()), imu.identity() == ImuIdentity::Unknown ? "UNKNOWN" :
      check(imuEligible(imu.identity(), board::imuCompatibilityValidated)),
      check(imuReady), check(controller.calibrated()), observedCheck(haveImu, controller.imuFresh(now)),
      check(noFault), check(idle), observedCheck(haveImu, timingOk));
  for (std::size_t axis = 0; axis < gimbal::axisCount; ++axis) {
    const auto& d = servos.diagnostics(axis);
    const bool fresh = controller.servoFresh(axis, now);
    const bool comm = d.haveResponse && now - d.lastResponseUs <= gimbal::maxServoAgeUs &&
                      d.lastResult == BusResult::Ok;
    const bool modeKnown = d.mode.valid && now - d.mode.atUs <= observationAgeUs;
    const auto torque = d.torqueState(now, observationAgeUs);
    const bool encoderOk = d.encoder.valid && d.encoder.value <= gimbal::maxEncoder;
    const bool inTravel = controller.servoInTravel(axis);
    ready &= comm && encoderOk && fresh && inTravel && modeKnown && d.mode.value == 0 &&
             torque == TorqueState::DisabledConfirmed;
    say("# ARM %s ID=%u communication=%s (%s) position_mode=%s encoder_valid=%s "
        "within_travel=%s fresh=%s torque_OFF=%s (%s)\n", axisName(axis), board::control.axes[axis].id,
        observedCheck(d.readAttempts > 0, comm), busResultName(d.lastResult),
        observedCheck(modeKnown, d.mode.value == 0), observedCheck(d.encoder.valid, encoderOk),
        observedCheck(fresh && encoderOk, inTravel), observedCheck(d.encoder.valid, fresh),
        observedCheck(torque != TorqueState::Unknown, torque == TorqueState::DisabledConfirmed),
        torqueName(torque));
  }
  say("# ARM READY: %s (read-only snapshot); staged target and torque enable: NOT_APPLICABLE until arm\n",
      ready ? "YES" : "NO");
  say("# Torque OFF UNKNOWN requires verified readback. Use recover for a latched fault.\n");
}

void printCalibration(std::uint32_t now) {
  const auto& d = controller.calibration();
  const auto elapsed = controller.calibrating() ? now - calibrationStartedUs : calibrationElapsedUs;
  const auto remaining = controller.calibrating() && elapsed < calibrationTimeoutUs ?
      calibrationTimeoutUs - elapsed : 0;
  say("# calibration active=%d complete=%d consecutive=%u/%u total_accepted=%u elapsed_us=%lu remaining_us=%lu "
      "gravity_rejects=%u gyro_rejects=%u orientation_resets=%u timing_resets=%u invalid=%u "
      "last=%s accel_g=%.4f gyro_rad_s=%.4f\n", controller.calibrating(), controller.calibrated(),
      d.consecutive, gimbal::calibrationSamples, d.accepted, us(elapsed), us(remaining),
      d.gravityRejects, d.gyroRejects, d.orientationResets, d.timingResets,
      d.invalidSamples, d.lastRejection, d.accelerationG, d.gyroRadSec);
}

void printTiming() {
  say("# timing_us (last,max) loop=%lu,%lu imu_poll=%lu,%lu servo_outer_poll=%lu,%lu "
      "servo_inner_poll=%lu,%lu target=%lu,%lu console=%lu,%lu telemetry=%lu,%lu arm=%lu,%lu "
      "dropped_csv=%lu dropped_diagnostics=%lu stage=%s\n",
      us(loopTime.last), us(loopTime.maximum), us(imuPollTime.last), us(imuPollTime.maximum),
      us(servoPollTime[0].last), us(servoPollTime[0].maximum), us(servoPollTime[1].last),
      us(servoPollTime[1].maximum), us(targetTime.last), us(targetTime.maximum), us(consoleTime.last),
      us(consoleTime.maximum), us(telemetryTime.last), us(telemetryTime.maximum), us(armTotal.last),
      us(armTotal.maximum), us(telemetryDrops), us(diagnosticTxDrops), gimbal::armStageName(sequence.stage()));
  say("# transaction_us (last,max) imu=%lu,%lu outer=%lu,%lu inner=%lu,%lu\n",
      us(imu.diagnostics().transaction.last), us(imu.diagnostics().transaction.maximum),
      us(servos.diagnostics(0).latency.last), us(servos.diagnostics(0).latency.maximum),
      us(servos.diagnostics(1).latency.last), us(servos.diagnostics(1).latency.maximum));
  for (unsigned i = 1; i < stageTime.size(); ++i) {
    if (stageTime[i].maximum != 0) {
      say("# %s last_max_us=%lu,%lu\n", gimbal::armStageName(static_cast<ArmStage>(i)),
          us(stageTime[i].last), us(stageTime[i].maximum));
    }
  }
}

void printFault(std::uint32_t now) {
  say("# fault state=%s primary=%s first_us=%lu last_us=%lu failed_stage=%s active_mask=0x%lx secondary_mask=0x%lx\n",
      gimbal::stateName(controller.state()), gimbal::faultName(faults.primary), us(faults.firstUs),
      us(faults.lastUs), gimbal::armStageName(faults.failedStage), us(faults.active), us(faults.secondary));
  for (unsigned i = 1; i <= static_cast<unsigned>(Fault::TorqueOffUnconfirmed); ++i) {
    const auto fault = static_cast<Fault>(i);
    if ((faults.active | faults.secondary) & gimbal::faultBit(fault)) {
      say("# fault %s %s\n", gimbal::faultName(fault),
          faults.active & gimbal::faultBit(fault) ? "active/latching" : "historical");
    }
  }
  for (std::size_t axis = 0; axis < gimbal::axisCount; ++axis) {
    const auto& d = servos.diagnostics(axis);
    say("# fault %s bus=%s torque=%s rollback=%s\n", axisName(axis), busResultName(d.lastResult),
        torqueName(d.torqueState(now, observationAgeUs)), busResultName(d.torqueCheck.result));
  }
}

void pollDiagnostics(std::uint32_t now) {
  if (!pages || outputSize > 384) {
    return;
  }
  for (unsigned i = 0; i < static_cast<unsigned>(Page::Count); ++i) {
    const auto page = static_cast<Page>(i);
    if ((pages & pageBit(page)) == 0) {
      continue;
    }
    pages &= ~pageBit(page);
    switch (page) {
      case Page::Bus:
        say("# bus UART1 baud=%lu rx=%d tx=%d timeout_us=%lu (-1 unavailable)\n",
            us(board::servoBaud), board::servoRx, board::servoTx, us(board::servoTimeoutUs));
        break;
      case Page::ServoOuter: printServo(0, now); break;
      case Page::ServoInner: printServo(1, now); break;
      case Page::Imu: printImu(now); break;
      case Page::Encoder:
        for (std::size_t axis = 0; axis < gimbal::axisCount; ++axis) {
          const auto& cfg = board::control.axes[axis];
          const auto& d = servos.diagnostics(axis);
          const bool fresh = controller.servoFresh(axis, now);
          say("# encoder %s ID=%u raw=%d speed_ticks_s=%d age_us=%ld center=%d "
              "direction=%d joint_rad=%.4f lower=%.4f upper=%.4f within=%s fresh=%s\n",
              axisName(axis), cfg.id, d.encoder.value, d.velocity.value, age(d.encoder, now),
              cfg.center, cfg.encoderDirection, d.encoder.valid && d.encoder.value <= gimbal::maxEncoder ?
              gimbal::encoderToPosition(cfg, d.encoder.value) : NAN, cfg.lowerRad, cfg.upperRad,
              observedCheck(fresh, controller.servoInTravel(axis)), observedCheck(d.encoder.valid, fresh));
          const auto& minimum = servoAngleMin[axis];
          const auto& maximum = servoAngleMax[axis];
          const bool known = minimum.valid && maximum.valid && minimum.value < maximum.value &&
                             maximum.value <= gimbal::maxEncoder;
          const int lower = gimbal::positionToEncoder(cfg, cfg.lowerRad);
          const int upper = gimbal::positionToEncoder(cfg, cfg.upperRad);
          say("# encoder %s internal_limits_ticks=%d,%d age_min_max_us=%ld,%ld software_within_internal=%s\n",
              axisName(axis), minimum.value, maximum.value, age(minimum, now), age(maximum, now),
              observedCheck(known, std::min(lower, upper) >= minimum.value &&
                                   std::max(lower, upper) <= maximum.value));
        }
        break;
      case Page::Calibration: printCalibration(now); break;
      case Page::Timing: printTiming(); break;
      case Page::Arm: printArm(now); break;
      case Page::Fault: printFault(now); break;
      default: break;
    }
    break;
  }
}

// --- Serial Command Parser ---
void handleCommand(const char* command) {
  if (std::strcmp(command, "help") == 0) {
    say("# help | version | status | calibrate | arm | disarm | recover | scan | stream on | stream off\n"
        "# diag all | bus | servo <ID> | imu | encoder | calibration | timing | arm | fault\n");
  } else if (std::strcmp(command, "version") == 0) {
    say("# esp32_gimbal git=%s built=%s %s\n", GIMBAL_REVISION, __DATE__, __TIME__);
  } else if (std::strcmp(command, "status") == 0) {
    printStatus(true);
  } else if (std::strcmp(command, "stream on") == 0) {
    streaming = true;
    say("# stream on\n");
    say("# ms,state,fault,calibrating,calibrated,roll_rad,pitch_rad,roll_joint_rad,pitch_joint_rad,"
        "roll_goal_rad,pitch_goal_rad,roll_speed_rad_s,pitch_speed_rad_s,roll_ref_rad_s,"
        "pitch_ref_rad_s,roll_cap_rad_s,pitch_cap_rad_s,imu_misses,roll_misses,pitch_misses,max_target_interval_us\n");
  } else if (std::strcmp(command, "stream off") == 0) {
    streaming = false;
    say("# stream off\n");
  } else if (std::strncmp(command, "diag ", 5) == 0) {
    const char* view = command + 5;
    if (std::strcmp(view, "all") == 0) {
      pages |= (1U << static_cast<unsigned>(Page::Count)) - 1;
    } else if (std::strcmp(view, "bus") == 0) {
      pages |= pageBit(Page::Bus) | pageBit(Page::ServoOuter) | pageBit(Page::ServoInner);
    } else if (std::strncmp(view, "servo ", 6) == 0) {
      char* end = nullptr;
      const auto id = std::strtol(view + 6, &end, 10);
      if (*end || (id != board::control.axes[0].id && id != board::control.axes[1].id)) {
        say("# diag servo requires configured ID %u or %u\n", board::control.axes[0].id,
            board::control.axes[1].id);
      } else {
        pages |= pageBit(id == board::control.axes[0].id ? Page::ServoOuter : Page::ServoInner);
      }
    } else {
      const char* names[] = {"imu", "encoder", "calibration", "timing", "arm", "fault"};
      unsigned i = 0;
      while (i < sizeof(names) / sizeof(names[0]) && std::strcmp(view, names[i]) != 0) {
        ++i;
      }
      if (i < sizeof(names) / sizeof(names[0])) {
        pages |= pageBit(static_cast<Page>(static_cast<unsigned>(Page::Imu) + i));
      } else {
        say("# unsupported diagnostic; use help\n");
      }
    }
  } else if (std::strcmp(command, "arm") == 0) {
    arm();
  } else if (!configured) {
    say("# hardware command unavailable; fix board configuration (diag arm)\n");
  } else if (std::strcmp(command, "calibrate") == 0) {
    calibrate();
  } else if (std::strcmp(command, "disarm") == 0) {
    stop(Fault::None);
  } else if (std::strcmp(command, "recover") == 0) {
    recover();
  } else if (std::strcmp(command, "scan") == 0) {
    if (controller.state() == State::Armed || sequence.busy() || rollingBackForRecovery ||
        controller.calibrating() || scanId <= 253) {
      say("# scan refused: requires idle, non-armed controller; use servo_test for stress testing\n");
    } else {
      scanId = 0;
      say("# scanning unicast IDs 0..253; disarm cancels\n");
    }
  } else {
    say("# unknown command, use help\n");
  }
}

// --- Periodic Input, Sensor & Bus Polling ---
// Bound USB input work per loop and discard overlong commands at the next newline.
void pollConsole() {
  static char line[32];
  static std::size_t used = 0;
  static bool overflow = false;
  for (int budget = 48; budget > 0 && Serial.available() > 0; --budget) {
    const int byte = Serial.read();
    if (byte == '\n' || byte == '\r') {
      if (overflow) {
        say("# command too long\n");
      } else if (used) {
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
    consumed = controller.state() == State::Armed || sequence.busy() || rollingBackForRecovery;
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
  if (lastImuPollUs) {
    imuPollTime.record(now - lastImuPollUs);
  }
  lastImuPollUs = now;
  gimbal::ImuSample sample{};
  const auto result = imu.read(sample);
  if (result != ImuReadResult::Ok) {
    ++imuMisses;
    if (result == ImuReadResult::InvalidSample) {
      controller.noteInvalidCalibrationSample();
    }
    return;
  }
  // The filter expects the accelerometer and gyro in the same camera coordinate frame.
  sample.accelerationG = gimbal::toCameraFrame(sample.accelerationG, board::imuToCamera);
  sample.gyroRadPerSec = gimbal::toCameraFrame(sample.gyroRadPerSec, board::imuToCamera);
  const bool wasCalibrating = controller.calibrating();
  controller.sampleImu(sample, micros());
  if (wasCalibrating && controller.calibrated()) {
    calibrationElapsedUs = micros() - calibrationStartedUs;
    say("# calibration complete, ready for arm checks\n");
  }
}

void pollServoBus(std::uint32_t now) {
  static std::uint32_t lastInspectionUs = 0;
  static unsigned inspection = 0;
  if (sequence.busy() || rollingBackForRecovery) {
    stepSequence();
    return;
  }
  if (now - lastServoPollUs >= servoPollPeriodUs) {
    lastServoPollUs = now;
    if (scanId <= 253) {
      const unsigned id = scanId++;
      const auto result = servos.ping(id);
      if (servos.lastDeviceError() >= 0) {
        say("# scan ID=%u result=%s status=%d latency_us=%lu\n", id, busResultName(result),
            servos.lastDeviceError(), us(servos.lastDurationUs()));
      }
      if (scanId == 254) {
        say("# scan complete\n");
      }
      return;
    }
    if (lastAxisPoll[nextAxis]) {
      servoPollTime[nextAxis].record(now - lastAxisPoll[nextAxis]);
    }
    lastAxisPoll[nextAxis] = now;
    sampleServo(nextAxis);
    nextAxis = (nextAxis + 1) % gimbal::axisCount;
  } else if (scanId > 253 && now - lastInspectionUs >= 20000) {
    lastInspectionUs = now;
    const auto axis = inspection % gimbal::axisCount;
    const auto id = board::control.axes[axis].id;
    if (inspection < gimbal::axisCount) {
      servos.readTorque(id);
    } else if (inspection < 2 * gimbal::axisCount) {
      servos.readMode(id);
    } else if (controller.state() != State::Armed) {
      const bool minimum = inspection < 3 * gimbal::axisCount;
      auto& observation = minimum ? servoAngleMin[axis] : servoAngleMax[axis];
      const int ticks = servos.inspectWord(id, minimum ? SMS_STS_MIN_ANGLE_LIMIT_L : SMS_STS_MAX_ANGLE_LIMIT_L);
      if (ticks >= 0) {
        observation.set(ticks, micros());
      } else {
        observation.valid = false;
      }
    }
    inspection = (inspection + 1) % (4 * gimbal::axisCount);
  }
}
}  // namespace

// --- Arduino Entry Points ---
void setup() {
  Serial.setTxBufferSize(512);
  Serial.begin(115200);
  configured = gimbal::validConfig(board::control) && gimbal::validMount(board::imuToCamera);
  if (!configured) {
    say("# invalid IDs, axis limits, or IMU mounting transform; use diag arm\n"); // DBG: Check board_config.hpp.
    return;
  }
  if (board::armButton >= 0) {
    pinMode(board::armButton, INPUT_PULLUP);
  }
  servoSerial.begin(board::servoBaud, SERIAL_8N1, board::servoRx, board::servoTx);
  for (std::size_t axis = 0; axis < gimbal::axisCount; ++axis) {
    const auto id = board::control.axes[axis].id;
    const auto ping = servos.ping(id);
    say("# startup servo %u ping=%s status=%d\n", id, busResultName(ping), servos.lastDeviceError());
    if (!torqueOff(axis)) {
      recordFault(Fault::TorqueOffUnconfirmed);
    }
  }
  if (Wire.begin(board::imuSda, board::imuScl, board::imuClockHz)) {
    Wire.setTimeOut(board::imuTimeoutMs);
    imuReady = imu.begin();
  }
  if (!imuReady) {
    recordFault(Fault::ImuStale);
    say("# MPU6050 unavailable; use diag imu\n");
  }
  say("# hold the camera level and use calibrate, or hold the local button for one second\n");
}

void loop() {
  const auto started = micros();
  // DBG: Pre-step guardrails — abort arming on stale IMU, or disarm on stale/out-of-travel feedback.
  if (configured && sequence.busy() && !sequence.rollingBack() && !controller.imuFresh(started)) {
    stop(Fault::ImuStale);
    armTotal.record(micros() - armStartedUs);
  }
  if (configured && controller.state() == State::Armed) {
    const auto problem = controller.staleFeedback(started);
    if (problem != Fault::None) {
      stop(problem);
    }
  }
  std::uint32_t now = micros();
  pollConsole(); // Allow a queued DISARM to cancel the next arming operation.
  consoleTime.record(micros() - now);
  if (configured) {
    controller.expireFeedback(micros());
    pollButton();
    pollImu(micros());
    now = micros();
    if (controller.calibrating() && now - calibrationStartedUs > calibrationTimeoutUs) {
      calibrationElapsedUs = now - calibrationStartedUs;
      stop(Fault::CalibrationTimeout);
      say("# calibration timed out; use diag calibration\n");
    }
    pollServoBus(now);
    now = micros();
    if (controller.state() == State::Armed && now - lastTargetUs >= targetPeriodUs) {
      targetTime.record(now - lastTargetUs);
      maxTargetIntervalUs = std::max(maxTargetIntervalUs, now - lastTargetUs);
      lastTargetUs = now;
      if (controller.updateTargets(now)) {
        servos.sendTargets(board::control, controller.target(),
                           controller.speedLimit(), board::servoAcceleration);
      } else {
        stop(controller.fault()); // DBG: Control update rejected; inspect `diag fault`.
      }
    }
  }
  now = micros();
  pollDiagnostics(now);
  drainOutput();
  if (streaming && now - lastTelemetryUs >= telemetryPeriodUs) {
    lastTelemetryUs = now;
    const auto telemetryStarted = micros();
    printStatus();
    telemetryTime.record(micros() - telemetryStarted);
  }
  delay(1);
  loopTime.record(micros() - started);
}
