#pragma once

// =============================================================================
// diagnostics.hpp
// Purpose: Lightweight telemetry and diagnostic data structures for the IMU,
//          STS servo bus, torque verification, and loop/transaction timing.
// Notes:   Header-only so both ESP32 firmware and native unit tests share it.
// =============================================================================

#include <array>
#include <cstdint>

// --- IMU Diagnostics ---
// Classified WHO_AM_I result used to gate arming compatibility checks.
enum class ImuIdentity { Unknown, Standard, Alternative, Unsupported };

// DBG: Alternative identities are only eligible when explicitly validated in board_config.hpp.
constexpr bool imuEligible(ImuIdentity identity, bool validated) {
  return identity == ImuIdentity::Standard ||
         (identity == ImuIdentity::Alternative && validated);
}

enum class ImuReadResult { Ok, NotReady, I2cError, InvalidSample };

// Tracks the most recent and worst-case elapsed duration (microseconds).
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

// Counters and last failure details surfaced by `diag imu` and `imu_test`.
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

// --- STS Bus Diagnostics ---
// Categorizes the outcome of a single UART transaction or register check.
enum class BusResult {
  Ok, Timeout, PartialResponse, InvalidHeader, InvalidId, InvalidLength, ChecksumError,
  DeviceError, RegisterMismatch, InvalidEncoder, UnknownError, NoAckExpected, Count
};

const char* busResultName(BusResult result);
const char* imuIdentityName(ImuIdentity identity);

// Confirmed torque status is valid only if backed by a fresh readback.
enum class TorqueState { Unknown, DisabledConfirmed, EnabledConfirmed };

// Timestamped integer observation (e.g., encoder ticks, mode, torque byte).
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

// Result of a write-then-readback verification on the STS torque register.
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

// Per-axis servo bus health metrics surfaced by `diag servo <ID>` and `diag bus`.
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

  // DBG: Returns Unknown if no torque readback exists or its age exceeds maxAge.
  TorqueState torqueState(std::uint32_t now, std::uint32_t maxAge) const {
    if (!torque.valid || now - torque.atUs > maxAge) {
      return TorqueState::Unknown;
    }
    return torque.value == 0 ? TorqueState::DisabledConfirmed : TorqueState::EnabledConfirmed;
  }
};

// Compares a verified register read against its expected value.
inline BusResult verifyRegister(BusResult read, int actual, int expected) {
  if (read != BusResult::Ok) {
    return read;
  }
  return actual == expected ? BusResult::Ok : BusResult::RegisterMismatch;
}
