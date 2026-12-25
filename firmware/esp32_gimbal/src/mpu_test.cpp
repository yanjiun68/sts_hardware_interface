// =============================================================================
// mpu_test.cpp
// Purpose: Standalone IMU diagnostic utility (PlatformIO env: imu_test).
//          Reports identity, register errors, sample rate/jitter, noise SD,
//          and integrated gyro angle every 1 s.
// Command: Send "zero" over serial (115200 baud) to reset integrated gyro.
// =============================================================================

#include "board_config.hpp"
#include "devices.hpp"

#include <cmath>
#include <cstring>

namespace {
// --- Sampling & Statistics State ---
Mpu6050 imu(board::imuAddress);
std::uint32_t windowStarted = 0;
std::uint32_t previousSample = 0;
bool havePrevious = false;
float integratedGyro[3]{};
Timing interval;
std::uint32_t shortestInterval = 0;
unsigned samples = 0;
float means[6]{}, squared[6]{};
gimbal::ImuSample latest{};
int raw[6]{};

// --- Periodic Diagnostic Report ---
void report(std::uint32_t now) {
  const auto& d = imu.diagnostics();
  Serial.printf("# identity=%s raw_id=%d ready=%d init_failures=%lu register_failures=%lu failed_register=%d expected=%d actual=%d\n",
                imuIdentityName(imu.identity()), d.identityByte, d.ready,
                static_cast<unsigned long>(d.initFailures), static_cast<unsigned long>(d.registerFailures), d.failedRegister,
                d.expectedRegisterValue, d.actualRegisterValue);
  Serial.printf("# sample_hz=%.1f interval_us_min_last_max=%lu,%lu,%lu transaction_max_us=%lu "
                "ok=%lu not_ready=%lu i2c=%lu invalid=%lu\n",
                samples * 1000000.0 / (now - windowStarted),
                static_cast<unsigned long>(shortestInterval), static_cast<unsigned long>(interval.last),
                static_cast<unsigned long>(interval.maximum), static_cast<unsigned long>(d.transaction.maximum),
                static_cast<unsigned long>(d.reads[0]), static_cast<unsigned long>(d.reads[1]),
                static_cast<unsigned long>(d.reads[2]), static_cast<unsigned long>(d.reads[3]));
  if (samples) {
    const auto& a = latest.accelerationG;
    const auto& g = latest.gyroRadPerSec;
    Serial.printf("# raw=%d,%d,%d,%d,%d,%d accel_g=%.4f,%.4f,%.4f magnitude=%.4f "
                  "gyro_rad_s=%.4f,%.4f,%.4f magnitude=%.4f\n",
                  raw[0], raw[1], raw[2], raw[3], raw[4], raw[5], a.x, a.y, a.z,
                  std::sqrt(a.x*a.x + a.y*a.y + a.z*a.z), g.x, g.y, g.z,
                  std::sqrt(g.x*g.x + g.y*g.y + g.z*g.z));
    Serial.print("# window_sd ax ay az gx gy gz:");
    for (float variance : squared) {
      Serial.printf(" %.5f", samples > 1 ? std::sqrt(variance / (samples - 1)) : 0.0f);
    }
    Serial.println();
    const float toDegrees = 360.0f / gimbal::twoPi;
    Serial.printf("# integrated_gyro_deg=%.2f,%.2f,%.2f (send zero to reset)\n",
                  integratedGyro[0] * toDegrees, integratedGyro[1] * toDegrees, integratedGyro[2] * toDegrees);
  }
  samples = 0;
  windowStarted = now;
  interval = {};
  shortestInterval = 0;
}
}  // namespace

// --- Arduino Entry Points ---
void setup() {
  Serial.setTxBufferSize(1024);
  Serial.begin(115200);
  if (Wire.begin(board::imuSda, board::imuScl, board::imuClockHz)) {
    Wire.setTimeOut(board::imuTimeoutMs);
    imu.begin(); // DBG: If ready=0 in report(), check identity/failed_register/expected/actual.
  }
  windowStarted = micros();
}

void loop() {
  if (imu.diagnostics().ready && imu.read(latest, raw) == ImuReadResult::Ok) {
    const std::uint32_t now = micros();
    if (havePrevious) {
      const auto elapsed = now - previousSample;
      if (elapsed <= gimbal::maxImuAgeUs) { // DBG: Skips integration across stale gaps.
        const float dt = elapsed * 1.0e-6f;
        integratedGyro[0] += latest.gyroRadPerSec.x * dt;
        integratedGyro[1] += latest.gyroRadPerSec.y * dt;
        integratedGyro[2] += latest.gyroRadPerSec.z * dt;
      }
      interval.record(elapsed);
      if (shortestInterval == 0 || elapsed < shortestInterval) {
        shortestInterval = elapsed;
      }
    }
    havePrevious = true;
    previousSample = now;
    ++samples;
    const auto a = latest.accelerationG;
    const auto g = latest.gyroRadPerSec;
    const float values[6] = {a.x, a.y, a.z, g.x, g.y, g.z};
    for (unsigned i = 0; i < 6; ++i) {
      if (samples == 1) {
        means[i] = values[i];
        squared[i] = 0;
      } else {
        const float delta = values[i] - means[i];
        means[i] += delta / samples;
        squared[i] += delta * (values[i] - means[i]);
      }
    }
  }
  const auto now = micros();
  if (now - windowStarted >= 1000000) {
    report(now);
  }
  // --- Serial Console ("zero") ---
  static char line[12];
  static std::size_t length = 0;
  static bool overflow = false;
  for (unsigned i = 0; i < 16 && Serial.available(); ++i) {
    const int byte = Serial.read();
    if (byte == '\r' || byte == '\n') {
      line[length] = '\0';
      if (!overflow && std::strcmp(line, "zero") == 0) {
        for (float& angle : integratedGyro) {
          angle = 0.0f;
        }
        havePrevious = false;
        Serial.println("# gyro integration reset");
      }
      length = 0;
      overflow = false;
    } else if (length < sizeof(line) - 1) {
      line[length++] = byte;
    } else {
      overflow = true;
    }
  }
  delay(2);
}
