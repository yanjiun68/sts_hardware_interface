#include <cassert>
#include <limits>
#include <new>

#include "../src/main.cpp"

HardwareSerial Serial(0);
TwoWire Wire;
std::uint32_t fakeClock = 100;

void HardwareSerial::flush(bool) {
  ++packetsThisLoop;
  const auto id = pending_[2];
  const auto instruction = pending_[4];
  const auto request = pending_;
  pending_.clear();
  if (instruction == 0x83) {
    ++syncWrites;
    return;
  }
  if (id >= servo.size() || !servo[id].online) {
    return;
  }
  auto& d = servo[id];
  std::vector<std::uint8_t> data;
  int defect = 0;
  if (instruction == 0x02) {
    const auto start = request[5];
    data.assign(d.regs.begin() + start, d.regs.begin() + start + request[6]);
    if (start == 56) {
      defect = d.motionPacketFault;
    }
  } else if (instruction == 0x03) {
    const auto start = request[5];
    if (start == 40) {
      const bool enable = request[6] == 1;
      if (enable) {
        ++d.enableWrites;
      } else {
        ++d.disableWrites;
      }
      if (!(enable ? d.ignoreEnable : d.ignoreDisable)) {
        d.regs[start] = request[6];
      }
    } else if (start == 41) {
      ++d.goalWrites;
      if (!d.ignoreGoal) {
        std::copy(request.begin() + 6, request.end() - 1, d.regs.begin() + start);
      }
    }
    if (d.noWriteAck) {
      return;
    }
  }
  std::vector<std::uint8_t> reply = {0xff, 0xff, id, static_cast<std::uint8_t>(data.size() + 2), 0};
  reply.insert(reply.end(), data.begin(), data.end());
  if (defect == 1) {
    return;
  }
  if (defect == 2) {
    rx.push_back(0xff);
    return;
  }
  if (defect == 3) {
    reply[2] = id + 1;
  }
  if (defect == 4) {
    reply[4] = 0x04;
  }
  if (defect == 6) {
    reply[0] = 0x55;
  }
  if (defect == 7) {
    ++reply[3];
  }
  std::uint8_t sum = 0;
  for (std::size_t i = 2; i < reply.size(); ++i) {
    sum += reply[i];
  }
  reply.push_back(defect == 5 ? sum : static_cast<std::uint8_t>(~sum));
  rx.insert(rx.end(), reply.begin(), reply.end());
}

namespace {
void startFirmware() {
  fakeClock = 100;
  servoSerial = HardwareSerial(1);
  Serial = HardwareSerial(0);
  Wire = TwoWire{};
  Wire.regs[0x75] = board::imuStandardIdentity;
  Wire.regs[0x3a] = 1;
  Wire.regs[0x3f] = 0x20; // +1 g on Z.
  for (unsigned id = 1; id <= 2; ++id) {
    servoSerial.servo[id].regs[57] = 8; // Encoder 2048.
  }
  imu = Mpu6050(board::imuAddress);
  controller.~Controller();
  new (&controller) gimbal::Controller(board::control);
  sequence = {};
  faults = {};
  streaming = false;
  rollingBackForRecovery = false;
  lastImuPollUs = lastServoPollUs = lastTargetUs = lastTelemetryUs = 0;
  lastAxisPoll = {};
  outputHead = outputSize = 0;
  pages = 0;
  nextAxis = 0;
  scanId = 254;
  setup();
}

void steps(unsigned count) {
  for (unsigned i = 0; i < count; ++i) {
    servoSerial.packetsThisLoop = 0;
    loop();
    assert(servoSerial.packetsThisLoop <= 3); // One stage, including recheck + write/read.
  }
}

void cmd(const char* command) {
  Serial.input(command);
  Serial.input("\n");
  steps(1);
}

void calibrateFirmware() {
  cmd("calibrate");
  steps(700);
  assert(controller.calibrated());
}

void communication() {
  startFirmware();
  assert(servos.ping(2) == BusResult::Ok);
  assert(servos.lastDeviceError() == 0);
  int ticks, speed;
  assert(servos.readMotion(2, ticks, speed) && ticks == 2048);
  const BusResult errors[] = {BusResult::Timeout, BusResult::PartialResponse, BusResult::InvalidId,
                              BusResult::DeviceError, BusResult::ChecksumError, BusResult::InvalidHeader,
                              BusResult::InvalidLength};
  for (unsigned i = 0; i < sizeof(errors) / sizeof(errors[0]); ++i) {
    servoSerial.servo[2].motionPacketFault = i + 1;
    assert(!servos.readMotion(2, ticks, speed));
    assert(servos.lastResult() == errors[i]);
  }
  auto& d = servoSerial.servo[2];
  d.motionPacketFault = 0;
  d.regs[57] = 16;
  assert(!servos.readMotion(2, ticks, speed));
  assert(servos.lastResult() == BusResult::InvalidEncoder);
  d.noWriteAck = true;
  assert(servos.setTorque(2, false));
  assert(servos.diagnostics(0).torqueCheck.write == BusResult::Timeout);
  d.ignoreDisable = true;
  d.regs[40] = 1;
  assert(!servos.setTorque(2, false));
  assert(servos.diagnostics(0).torqueCheck.result == BusResult::RegisterMismatch);
  assert(servos.diagnostics(0).torqueState(micros(), observationAgeUs) == TorqueState::Unknown);
}

void imuResults() {
  startFirmware();
  assert(imu.identity() == ImuIdentity::Standard);
  assert(imuEligible(imu.identity(), false));
  Wire.regs[0x75] = board::imuAlternativeIdentity;
  assert(imu.begin());
  assert(imu.identity() == ImuIdentity::Alternative);
  assert(!imuEligible(imu.identity(), false));
  assert(imuEligible(imu.identity(), true));
  Wire.regs[0x75] = 0x33;
  assert(!imu.begin());
  assert(imu.identity() == ImuIdentity::Unsupported);
  assert(!imuEligible(imu.identity(), true));
  Wire.regs[0x75] = board::imuStandardIdentity;
  Wire.brokenRegister = 0x1b;
  Wire.regs[0x1b] = 0;
  assert(!imu.begin() && !imu.diagnostics().ready && imu.diagnostics().failedRegister == 0x1b);
  Wire.brokenRegister = -1;
  assert(imu.begin());
  gimbal::ImuSample sample;
  assert(imu.read(sample) == ImuReadResult::Ok);
  const auto last = imu.diagnostics().lastSampleUs;
  Wire.regs[0x3a] = 0;
  assert(imu.read(sample) == ImuReadResult::NotReady);
  assert(imu.diagnostics().lastSampleUs == last);
  Wire.regs[0x3a] = 1;
  Wire.regs[0x3f] = 0;
  assert(imu.read(sample) == ImuReadResult::InvalidSample);
  assert(imu.diagnostics().lastSampleUs == last);
  Wire.online = false;
  assert(imu.read(sample) == ImuReadResult::I2cError);
  assert(!imu.begin() && imu.identity() == ImuIdentity::Unknown && !imu.diagnostics().haveSample);
}

void commissionAndOperate() {
  startFirmware();
  assert(!streaming);
  cmd("arm");
  steps(20);
  assert(!sequence.busy() && servoSerial.servo[2].enableWrites == 0);
  calibrateFirmware();
  cmd("diag arm");
  steps(20);
  assert(Serial.consoleOutput.find("ARM READY: YES") != std::string::npos);
  assert(servoSerial.servo[1].enableWrites == 0 && servoSerial.servo[2].enableWrites == 0);
  cmd("arm");
  cmd("arm");
  cmd("scan");
  steps(40);
  assert(controller.state() == State::Armed);
  assert(Serial.consoleOutput.find("scan refused") != std::string::npos);
  assert(servoSerial.servo[1].enableWrites == 1 && servoSerial.servo[2].enableWrites == 1);
  cmd("stream on");
  steps(120);
  assert(streaming && servoSerial.syncWrites > 0);
  cmd("stream off");
  assert(!streaming);
  cmd("disarm");
  steps(15);
  assert(controller.state() == State::Disarmed && !sequence.busy());
  assert(servoSerial.servo[1].regs[40] == 0 && servoSerial.servo[2].regs[40] == 0);
}

void failureAndRecovery() {
  startFirmware();
  calibrateFirmware();
  servoSerial.servo[1].ignoreEnable = true;
  // Outer enables successfully, then its rollback write cannot remove torque.
  servoSerial.servo[2].ignoreDisable = false;
  cmd("arm");
  while (sequence.busy() && sequence.stage() != ArmStage::EnableInner) {
    steps(1);
  }
  assert(sequence.stage() == ArmStage::EnableInner && servoSerial.servo[2].regs[40] == 1);
  servoSerial.servo[2].ignoreDisable = true;
  steps(20);
  assert(controller.state() == State::Fault && controller.fault() == Fault::ArmingFailed);
  assert(faults.failedStage == ArmStage::EnableInner);
  assert(faults.secondary & gimbal::faultBit(Fault::TorqueOffUnconfirmed));
  assert(servos.diagnostics(0).torqueCheck.result == BusResult::RegisterMismatch);
  assert(servoSerial.servo[1].disableWrites >= 3);
  cmd("recover");
  steps(20);
  assert(controller.state() == State::Fault);
  servoSerial.servo[2].ignoreDisable = false;
  servoSerial.servo[1].online = false;
  cmd("recover");
  steps(20);
  assert(controller.state() == State::Fault);
  servoSerial.servo[1].online = true;
  cmd("recover");
  steps(20);
  assert(controller.state() == State::Disarmed && faults.active == 0);
  assert(faults.primary == Fault::ArmingFailed && faults.secondary != 0);
  assert(servoSerial.servo[1].enableWrites == 1 && servoSerial.servo[2].enableWrites == 1);
}

void stageRefusals() {
  startFirmware();
  calibrateFirmware();
  cmd("arm");
  cmd("disarm");
  steps(10);
  assert(!sequence.busy() && servoSerial.servo[2].enableWrites == 0);
  servoSerial.servo[2].regs[33] = 1;
  cmd("arm");
  steps(25);
  assert(faults.failedStage == ArmStage::ModeOuter);
  servoSerial.servo[2].regs[33] = 0;
  cmd("recover");
  steps(15);
  servoSerial.servo[2].ignoreGoal = true;
  cmd("arm");
  steps(25);
  assert(faults.failedStage == ArmStage::TargetOuter);
  cmd("recover");
  steps(15);
  servoSerial.servo[2].ignoreGoal = false;
  cmd("arm");
  while (sequence.busy() && sequence.stage() != ArmStage::VerifyOuter) {
    steps(1);
  }
  assert(sequence.stage() == ArmStage::VerifyOuter);
  servoSerial.servo[2].regs[56] = 4;
  steps(20);
  assert(faults.failedStage == ArmStage::VerifyOuter);
  assert(servoSerial.servo[1].enableWrites == 0 && servoSerial.servo[2].enableWrites == 0);
  cmd("recover");
  steps(15);
  servoSerial.servo[2].ignoreEnable = true;
  cmd("arm");
  steps(40);
  assert(faults.failedStage == ArmStage::EnableOuter);
  assert(servoSerial.servo[1].enableWrites == 0);
}

void feedbackAndCalibration() {
  startFirmware();
  cmd("calibrate");
  steps(5);
  fakeClock += 60000;
  steps(5);
  assert(controller.calibration().timingResets > 0);
  Wire.regs[0x43] = 0x20;
  steps(5);
  assert(controller.calibration().gyroRejects > 0);
  fakeClock += calibrationTimeoutUs;
  steps(10);
  assert(controller.fault() == Fault::CalibrationTimeout);
  Wire.regs[0x43] = 0;
  cmd("recover");
  steps(15);
  assert(controller.state() == State::Disarmed && !controller.calibrated());
  calibrateFirmware();
  cmd("arm");
  steps(30);
  assert(controller.state() == State::Armed);
  Wire.regs[0x3a] = 0;
  steps(80);
  assert(controller.fault() == Fault::ImuStale);
  assert(!controller.calibrated());
  assert(servoSerial.servo[1].regs[40] == 0 && servoSerial.servo[2].regs[40] == 0);
  cmd("recover");
  steps(20);
  assert(controller.state() == State::Fault);
}

void rolloverAndConfiguration() {
  gimbal::Config config = board::control;
  gimbal::Controller unit(config);
  config.travelVerified = false;
  assert(unit.prepareArm(0));
  config.axes[0].id = config.axes[1].id;
  assert(!gimbal::validConfig(config));
  startFirmware();
  fakeClock = std::numeric_limits<std::uint32_t>::max() - 1000;
  calibrateFirmware();
  cmd("arm");
  steps(50);
  assert(controller.state() == State::Armed);
  servoSerial.servo[2].online = false;
  steps(120);
  assert(controller.fault() == Fault::OuterStale);
  assert(faults.secondary & gimbal::faultBit(Fault::TorqueOffUnconfirmed));
}
}  // namespace

int main() {
  communication();
  imuResults();
  commissionAndOperate();
  failureAndRecovery();
  stageRefusals();
  feedbackAndCalibration();
  rolloverAndConfiguration();
}
