#pragma once

#include "gimbal.hpp"

namespace gimbal {

enum class ArmStage : std::uint8_t {
  Idle, DisableOuter, DisableInner, ReadOuter, ReadInner, Prepare,
  ModeOuter, ModeInner, TargetOuter, TargetInner, VerifyOuter, VerifyInner,
  EnableOuter, EnableInner, Final, RollbackOuter, RollbackInner
};

inline const char* armStageName(ArmStage stage) {
  switch (stage) {
    case ArmStage::Idle: return "idle";
    case ArmStage::DisableOuter: return "disable_outer";
    case ArmStage::DisableInner: return "disable_inner";
    case ArmStage::ReadOuter: return "read_outer";
    case ArmStage::ReadInner: return "read_inner";
    case ArmStage::Prepare: return "prepare";
    case ArmStage::ModeOuter: return "mode_outer";
    case ArmStage::ModeInner: return "mode_inner";
    case ArmStage::TargetOuter: return "target_outer";
    case ArmStage::TargetInner: return "target_inner";
    case ArmStage::VerifyOuter: return "verify_outer";
    case ArmStage::VerifyInner: return "verify_inner";
    case ArmStage::EnableOuter: return "enable_outer";
    case ArmStage::EnableInner: return "enable_inner";
    case ArmStage::Final: return "final";
    case ArmStage::RollbackOuter: return "rollback_outer";
    case ArmStage::RollbackInner: return "rollback_inner";
  }
  return "unknown";
}

// The scheduler calls advance once after each bounded operation. Both rollback
// stages always run, including when the first one fails.
class ArmSequence {
public:
  ArmStage stage() const { return stage_; }
  ArmStage failedStage() const { return failed_; }
  bool busy() const { return stage_ != ArmStage::Idle; }
  bool rollingBack() const { return stage_ >= ArmStage::RollbackOuter; }

  bool start() {
    if (busy()) {
      return false;
    }
    failed_ = ArmStage::Idle;
    stage_ = ArmStage::DisableOuter;
    return true;
  }

  void stop() {
    if (!rollingBack()) {
      stage_ = ArmStage::RollbackOuter;
    }
  }

  void advance(bool success) {
    if (!busy()) {
      return;
    }
    if (rollingBack()) {
      stage_ = stage_ == ArmStage::RollbackOuter ? ArmStage::RollbackInner : ArmStage::Idle;
    } else if (!success) {
      failed_ = stage_;
      stop();
    } else if (stage_ == ArmStage::Final) {
      stage_ = ArmStage::Idle;
    } else {
      stage_ = static_cast<ArmStage>(static_cast<unsigned>(stage_) + 1);
    }
  }

private:
  ArmStage stage_ = ArmStage::Idle;
  ArmStage failed_ = ArmStage::Idle;
};

constexpr std::uint32_t faultBit(Fault fault) {
  return fault == Fault::None ? 0U : 1U << static_cast<unsigned>(fault);
}

struct FaultHistory {
  Fault primary = Fault::None;
  std::uint32_t active = 0;
  std::uint32_t secondary = 0;
  std::uint32_t firstUs = 0;
  std::uint32_t lastUs = 0;
  ArmStage failedStage = ArmStage::Idle;

  void record(Fault fault, std::uint32_t now, ArmStage stage = ArmStage::Idle) {
    if (fault == Fault::None) {
      return;
    }
    if (active == 0) {
      *this = {};
      primary = fault;
      firstUs = now;
    }
    active |= faultBit(fault);
    if (fault != primary) {
      secondary |= faultBit(fault);
    }
    lastUs = now;
    if (failedStage == ArmStage::Idle) {
      failedStage = stage;
    }
  }
};
}  // namespace gimbal
