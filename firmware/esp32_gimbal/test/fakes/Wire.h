#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

class TwoWire {
public:
  bool begin(int, int, std::uint32_t) { return online; }
  void setTimeOut(unsigned) {}
  void beginTransmission(std::uint8_t) { written_.clear(); }
  std::size_t write(std::uint8_t byte) {
    written_.push_back(byte);
    return 1;
  }
  int endTransmission(bool = true) {
    if (!online || written_.empty()) {
      return 2;
    }
    reg_ = written_[0];
    if (written_.size() == 2 && reg_ != brokenRegister) {
      regs[reg_] = written_[1];
    }
    return 0;
  }
  std::size_t requestFrom(std::uint8_t, std::size_t count) {
    left_ = online ? count : 0;
    return left_;
  }
  int read() {
    if (!left_) {
      return -1;
    }
    --left_;
    return regs[reg_++];
  }

  bool online = true;
  int brokenRegister = -1;
  std::array<std::uint8_t, 256> regs{};

private:
  std::vector<std::uint8_t> written_;
  std::uint8_t reg_ = 0;
  std::size_t left_ = 0;
};
extern TwoWire Wire;
