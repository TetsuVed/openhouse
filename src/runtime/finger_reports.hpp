#pragma once
#include "lh/session.hpp"
#include "lh/types.hpp"

namespace lh::runtime {

// Private to the statically linked runtime and driver. Arrival time is in HostNow's clock.
struct FingerReport {
  uint64_t sequence;
  double time;
  std::array<double, 4> proximity;
  double trigger, grip;
  bool click, triggerTouch, a, b, stick, pad, system;
};

struct FingerBatch {
  std::array<FingerReport, 64> reports;
  size_t count = 0;
  bool overflow = false;

  void Push(const ControllerInput& s, uint64_t sequence, double time) {
    if (count == reports.size()) { overflow = true; return; }
    reports[count++] = {sequence, time, {s.fingerIndex, s.fingerMiddle, s.fingerRing, s.fingerPinky},
                        s.trigger, s.gripForce, s.triggerClick, s.triggerTouch, s.aTouch, s.bTouch,
                        s.thumbstickTouch, s.trackpadTouch, s.systemTouch};
  }
};

struct FingerSource {
  virtual bool SelectFingers(const std::string& serial) = 0;
  virtual bool TakeFingers(const std::string& serial, FingerBatch& out) = 0;
};

}  // namespace lh::runtime
