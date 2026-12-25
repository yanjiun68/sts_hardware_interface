// =============================================================================
// i2c_scanner.cpp
// Purpose: Standalone I2C bus discovery utility (PlatformIO env: i2c_scanner).
//          Scans 0x08..0x77 and probes MPU6050 WHO_AM_I on 0x68 / 0x69 using
//          both repeated-start and stop-then-read transactions.
// Notes:   Read-only diagnostic; does not configure the IMU or servo bus.
// =============================================================================

#include <Arduino.h>
#include <Wire.h>

#include <cstddef>
#include <cstdint>

namespace {
// --- Bus Configuration ---
// Match the generic gimbal wiring and scan at standard I2C speed.
constexpr int sdaPin = 21;
constexpr int sclPin = 22;
constexpr std::uint32_t busClockHz = 100000;
constexpr std::uint8_t whoAmIRegister = 0x75;
constexpr int expectedIdentity = 0x68;

// --- Register Probe Helpers ---
int readRegister(std::uint8_t address, std::uint8_t reg, bool stopAfterRegister) {
  Wire.beginTransmission(address);
  Wire.write(reg); // Select the register. Its value arrives in the read phase.
  if (Wire.endTransmission(stopAfterRegister) != 0 ||
      Wire.requestFrom(address, std::size_t{1}, true) != 1) {
    return -1;
  }
  return Wire.read();
}

void printRegister(std::uint8_t address, const char* name, std::uint8_t reg) {
  const int value = readRegister(address, reg, false);
  if (value < 0) {
    Serial.printf("  %s [0x%02X]: no data received\n", name, static_cast<unsigned>(reg));
    return;
  }
  Serial.printf("  %s [0x%02X]: 0x%02X%s\n", name, static_cast<unsigned>(reg),
                static_cast<unsigned>(value), value == reg ? " (same as register address)" : "");
}

void printIdentity(const char* method, int identity) {
  if (identity < 0) {
    Serial.printf("  %s: no data received\n", method);
    return;
  }
  Serial.printf("  %s: 0x%02X (%s)\n", method, static_cast<unsigned>(identity),
                identity == expectedIdentity ? "matches MPU6050" : "expected 0x68");
}
}  // namespace

// --- Arduino Entry Points ---
void setup() {
  Serial.begin(115200);
  if (!Wire.begin(sdaPin, sclPin, busClockHz)) {
    while (true) {
      Serial.println("I2C initialization failed"); // DBG: Check SDA/SCL pin assignment or bus shorts.
      delay(2000);
    }
  }
  Wire.setTimeOut(10);
}

void loop() {
  Serial.printf("Scanning I2C on SDA GPIO %d, SCL GPIO %d at %lu Hz\n",
                sdaPin, sclPin, static_cast<unsigned long>(busClockHz));
  unsigned found = 0;
  for (std::uint8_t address = 0x08; address <= 0x77; ++address) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() != 0) {
      continue;
    }
    ++found;
    Serial.printf("I2C device found at 0x%02X\n", static_cast<unsigned>(address));
    if (address == 0x68 || address == 0x69) {
      Serial.printf("  WHO_AM_I register 0x%02X returned\n",
                    static_cast<unsigned>(whoAmIRegister));
      // DBG: Compare both read styles to spot clone/bus repeated-start quirks.
      const int repeatedStart = readRegister(address, whoAmIRegister, false);
      const int stopThenRead = readRegister(address, whoAmIRegister, true);
      printIdentity("Repeated start", repeatedStart);
      printIdentity("Stop then read", stopThenRead);
      if (repeatedStart != expectedIdentity && stopThenRead != expectedIdentity) {
        // DBG: Dump key config registers when identity does not match 0x68.
        printRegister(address, "PWR_MGMT_1", 0x6B);
        printRegister(address, "GYRO_CONFIG", 0x1B);
        printRegister(address, "ACCEL_CONFIG", 0x1C);
      }
    }
  }
  Serial.printf("Devices found: %u\n\n", found);
  delay(3000);
}
