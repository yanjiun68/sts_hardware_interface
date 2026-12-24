#pragma once

#include <array>
#include <cstdint>

enum class ImuIdentity { Unknown, Standard, Alternative, Unsupported };

constexpr bool imuEligible(ImuIdentity identity, bool validated) {
  return identity == ImuIdentity::Standard ||
         (identity == ImuIdentity::Alternative && validated);
}

enum class ImuReadResult { Ok, NotReady, I2cError, InvalidSample };

struct Timing {
  std::uint32_t last = 0;
  std::uint32_t maximum = 0;
  void record(std::uint32_t elapsed) {
    last = elapsed;
    if (elapsed > maximum) {
      maximum = elapsed;
    }
  }
};

struct ImuDiagnostics {
  std::array<std::uint32_t, 4> reads{};
  std::uint32_t initFailures = 0;
  std::uint32_t registerFailures = 0;
  int identityByte = -1;
  int failedRegister = -1;
  int expectedRegisterValue = -1;
  int actualRegisterValue = -1;
  bool ready = false;
  bool haveSample = false;
  std::uint32_t lastSampleUs = 0;
  Timing sampleInterval;
  Timing transaction;
};

enum class BusResult {
  Ok, Timeout, PartialResponse, InvalidHeader, InvalidId, InvalidLength, ChecksumError,
  DeviceError, RegisterMismatch, InvalidEncoder, UnknownError, NoAckExpected, Count
};

const char* busResultName(BusResult result);
const char* imuIdentityName(ImuIdentity identity);

enum class TorqueState { Unknown, DisabledConfirmed, EnabledConfirmed };

struct Observation {
  int value = -1;
  std::uint32_t atUs = 0;
  bool valid = false;
  void set(int observed, std::uint32_t nowUs) {
    value = observed;
    atUs = nowUs;
    valid = true;
  }
};

struct TorqueCheck {
  int requested = -1;
  int actual = -1;
  int deviceError = -1;
  int writeDeviceError = -1;
  BusResult write = BusResult::UnknownError;
  BusResult read = BusResult::UnknownError;
  BusResult result = BusResult::UnknownError;
  std::uint32_t durationUs = 0;
};

struct ServoDiagnostics {
  std::uint32_t readAttempts = 0;
  std::array<std::uint32_t, static_cast<unsigned>(BusResult::Count)> reads{};
  std::uint32_t consecutiveFailures = 0;
  std::uint32_t lastResponseUs = 0;
  bool haveResponse = false;
  Timing latency;
  BusResult lastResult = BusResult::UnknownError;
  Observation deviceError, encoder, velocity, torque, mode;
  TorqueCheck torqueCheck;

  TorqueState torqueState(std::uint32_t now, std::uint32_t maxAge) const {
    if (!torque.valid || now - torque.atUs > maxAge) {
      return TorqueState::Unknown;
    }
    return torque.value == 0 ? TorqueState::DisabledConfirmed : TorqueState::EnabledConfirmed;
  }
};

inline BusResult verifyRegister(BusResult read, int actual, int expected) {
  if (read != BusResult::Ok) {
    return read;
  }
  return actual == expected ? BusResult::Ok : BusResult::RegisterMismatch;
}
