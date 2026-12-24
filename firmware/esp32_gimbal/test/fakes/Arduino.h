#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>
#include <vector>

constexpr int INPUT_PULLUP = 0;
constexpr int LOW = 0;
constexpr int SERIAL_8N1 = 0;

extern std::uint32_t fakeClock;
inline std::uint32_t micros() { return fakeClock; }
inline std::uint32_t millis() { return fakeClock / 1000; }
inline void delay(unsigned ms) { fakeClock += ms * 1000; }
inline void delayMicroseconds(unsigned us) { fakeClock += us; }
inline void pinMode(int, int) {}
inline int digitalRead(int) { return 1; }

struct FakeServo {
  bool online = true;
  bool ignoreDisable = false;
  bool ignoreEnable = false;
  bool noWriteAck = false;
  bool ignoreGoal = false;
  int motionPacketFault = 0;
  std::array<std::uint8_t, 256> regs{};
  unsigned enableWrites = 0, disableWrites = 0, goalWrites = 0;
};

class HardwareSerial {
public:
  explicit HardwareSerial(int port) : port_(port) {}
  void setTxBufferSize(unsigned) {}
  void begin(std::uint32_t, int = 0, int = 0, int = 0) {}
  int availableForWrite() const { return txCapacity; }
  int available() const { return rx.size(); }
  int read() {
    if (rx.empty()) {
      return -1;
    }
    const int result = rx.front();
    rx.pop_front();
    return result;
  }
  std::size_t write(std::uint8_t byte) { return write(&byte, 1); }
  std::size_t write(const std::uint8_t* data, std::size_t length) {
    if (port_ == 0) {
      consoleOutput.append(reinterpret_cast<const char*>(data), length);
    } else {
      pending_.insert(pending_.end(), data, data + length);
    }
    return length;
  }
  void flush(bool);
  void input(const char* text) {
    while (*text) {
      rx.push_back(*text++);
    }
  }

  std::array<FakeServo, 3> servo{};
  std::deque<std::uint8_t> rx;
  std::string consoleOutput;
  int txCapacity = 512;
  unsigned syncWrites = 0;
  unsigned packetsThisLoop = 0;

private:
  int port_;
  std::vector<std::uint8_t> pending_;
};

extern HardwareSerial Serial;
