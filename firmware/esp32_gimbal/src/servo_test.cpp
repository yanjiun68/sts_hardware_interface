// =============================================================================
// servo_test.cpp
// Purpose: Standalone read-only STS servo bus diagnostic (PlatformIO env:
//          servo_test). Supports ID scanning and repeated readMotion stress
//          tests with per-error result breakdowns and latency stats.
// Commands: scan | test [1..10000]  (default 1000 reads per configured axis)
// =============================================================================

#include "board_config.hpp"
#include "devices.hpp"
#include "SMS_STS.h"

#include <cstdlib>
#include <cstring>

namespace {
// --- Bus Instance ---
HardwareSerial uart(1);
StsBus bus(uart);

// --- Per-Servo Read-Only Stress Report ---
void report(std::uint8_t id, unsigned count) {
  const auto ping = bus.ping(id);
  Serial.printf("# ID %u ping=%s status=%d latency_us=%lu\n", id, busResultName(ping),
                bus.lastDeviceError(), static_cast<unsigned long>(bus.lastDurationUs()));
  const int mode = bus.readMode(id);
  const int torque = bus.readTorque(id);
  const int voltage = bus.inspectByte(id, SMS_STS_PRESENT_VOLTAGE);
  const int temp = bus.inspectByte(id, SMS_STS_PRESENT_TEMPERATURE);
  const int minAngle = bus.inspectWord(id, SMS_STS_MIN_ANGLE_LIMIT_L);
  const int maxAngle = bus.inspectWord(id, SMS_STS_MAX_ANGLE_LIMIT_L);
  unsigned passed = 0;
  std::uint32_t maxUs = 0;
  std::array<unsigned, static_cast<unsigned>(BusResult::Count)> results{};
  int position = -1, velocity = 0, ticks, speed;
  for (unsigned i = 0; i < count; ++i) {
    if (bus.readMotion(id, ticks, speed)) {
      ++passed;
      position = ticks;
      velocity = speed;
    }
    maxUs = max(maxUs, bus.lastDurationUs());
    ++results[static_cast<unsigned>(bus.lastResult())];
    delay(1);
  }
  Serial.printf("# ID %u mode=%d torque=%d voltage_raw=%d temp_raw=%d limits_ticks=%d,%d "
                "encoder=%d speed_ticks_s=%d ok=%u failed=%u max_us=%lu (-1 unavailable; speed valid with encoder)\n",
                id, mode, torque, voltage, temp, minAngle, maxAngle, position, velocity, passed,
                count - passed, static_cast<unsigned long>(maxUs));
  for (unsigned i = 1; i < results.size(); ++i) {
    if (results[i]) {
      // DBG: Prints counts of each non-Ok BusResult (timeout, checksum, etc.).
      Serial.printf("# %s=%u\n", busResultName(static_cast<BusResult>(i)), results[i]);
    }
  }
}

// --- Serial Command Handler ---
void command(const char* line) {
  if (std::strcmp(line, "scan") == 0) {
    unsigned found = 0;
    for (unsigned id = 0; id <= 253; ++id) {
      bus.ping(id);
      if (bus.lastDeviceError() >= 0) {
        ++found;
        Serial.printf("# ID %u status=%d latency_us=%lu\n", id, bus.lastDeviceError(),
                      static_cast<unsigned long>(bus.lastDurationUs()));
      }
      delay(1);
    }
    Serial.printf("# discovered=%u\n", found);
    return;
  }
  unsigned count = 1000;
  if (std::strncmp(line, "test ", 5) == 0) {
    char* end = nullptr;
    const unsigned long parsed = std::strtoul(line + 5, &end, 10);
    if (*end || parsed == 0 || parsed > 10000) {
      Serial.println("# usage: test [1..10000]");
      return;
    }
    count = parsed;
  } else if (std::strcmp(line, "test") != 0) {
    Serial.println("# commands: scan | test [1..10000]");
    return;
  }
  for (const auto& axis : board::control.axes) {
    report(axis.id, count);
  }
}
}  // namespace

// --- Arduino Entry Points ---
void setup() {
  Serial.begin(115200);
  uart.begin(board::servoBaud, SERIAL_8N1, board::servoRx, board::servoTx);
  Serial.printf("# servo diagnostics: UART1 baud=%lu RX=GPIO%d TX=GPIO%d\n",
                static_cast<unsigned long>(board::servoBaud), board::servoRx, board::servoTx);
  Serial.println("# read-only; -1 means unavailable. Commands: scan | test [count=1000]");
}

void loop() {
  static char line[32];
  static std::size_t length = 0;
  static bool overflow = false;
  while (Serial.available()) {
    const int byte = Serial.read();
    if (byte == '\r' || byte == '\n') {
      if (overflow) {
        Serial.println("# command too long"); // DBG: Input exceeded 31 chars before newline.
      } else if (length) {
        line[length] = '\0';
        command(line);
      }
      length = 0;
      overflow = false;
    } else if (length < sizeof(line) - 1) {
      line[length++] = byte;
    } else {
      overflow = true;
    }
  }
  delay(1);
}
