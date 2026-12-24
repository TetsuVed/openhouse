#pragma once
#include <algorithm>
#include <cmath>
#include "runtime/finger_reports.hpp"
#include "finger_calibration_protocol.hpp"

namespace lh::openvr {

using FingerValues = std::array<double, 4>;

inline bool UnitReading(double x) { return std::isfinite(x) && x >= 0 && x <= 1; }

struct FingerProfile {
  FingerValues open{}, rest{}, closed{};
  bool operator==(const FingerProfile&) const = default;

  int InvalidFinger(const FingerValues& width = {}) const {
    for (int i = 0; i < 4; ++i)
      if (!UnitReading(open[i]) || !UnitReading(rest[i]) || !UnitReading(closed[i]) ||
          !UnitReading(width[i]) || width[i] > .060000001 ||
          closed[i] - open[i] + 1e-9 < std::max(.20, 5 * width[i]) ||
          rest[i] < open[i] - .060000001 || rest[i] > closed[i] + .060000001) return i;
    return -1;
  }

  std::array<float, 4> Targets(FingerValues p) const {
    std::array<float, 4> result;
    for (int i = 0; i < 4; ++i)
      result[i] = UnitReading(p[i]) ? float(std::clamp((p[i] - open[i]) / (closed[i] - open[i]), 0., 1.)) : 0;
    return result;
  }
};

// Steps 0..2 measure rest, closed, open (in that order). Two natural curls per finger from an open hand; each
// curl is followed by an extension/return hold. Neighbor motion is not a failure.
struct FingerCalibration {
  static constexpr int kVerified = finger_calibration_protocol::kVerified;
  FingerProfile candidate;
  FingerValues widths{}, raw{};
  std::array<float, 4> initial{};
  float peak = 0.f;
  int step = 0, failedFinger = -1;
  unsigned neighbours = 0;
  const char* error = "";
  bool measuring = false, haveRaw = false, preview = false, ignoreTriggerTouch = false;
  size_t count = 0;
  double start = 0, first = 0, last = 0, rawTime = 0;
  uint64_t sequence = 0;
  std::array<FingerValues, 1024> samples;

  void Begin(double now) {
    measuring = true;
    error = "";
    failedFinger = -1;
    count = 0;
    start = now;
  }

  void Reject(const char* reason, int finger = -1) {
    error = reason;
    failedFinger = finger;
    measuring = false;
  }

  void Tick(double now) {
    if (measuring && now - start >= 4) Reject("sparse");
  }

  bool Receive(const runtime::FingerReport& r) {
    if (!std::isfinite(r.time) || r.time < last) return false;
    last = r.time;
    if (r.sequence && r.sequence <= sequence) return true;
    if (r.sequence) {
      sequence = r.sequence;
      raw = r.proximity;
      rawTime = r.time;
      haveRaw = std::all_of(raw.begin(), raw.end(), UnitReading);
    }
    if (!measuring || r.time - start < .3 - 1e-9) return true;
    if (r.time - start > 4) Reject("sparse");
    else if (r.triggerUnknown || !UnitReading(r.trigger) || r.trigger > .05 || r.click) Reject("trigger");
    else if (r.sequence) {
      // Only A1 reports refresh trigger touch and grip force.
      if (step == 2 && r.triggerTouch && !ignoreTriggerTouch) Reject("trigger");
      else if (!UnitReading(r.grip) || r.grip > .35) Reject("grip");
      else if (!haveRaw || count == samples.size()) Reject("invalid");
      else {
        if (!count) first = r.time;
        samples[count++] = raw;
        if (count >= 5 && r.time - first >= .5 - 1e-9) Finish();
      }
    }
    return true;
  }

 private:
  void Finish() {
    FingerValues median, variation;
    std::array<double, 1024> values;
    auto percentile = [&](double fraction) {
      const double index = fraction * (count - 1);
      return std::lerp(values[size_t(index)], values[size_t(std::ceil(index))], index - std::floor(index));
    };
    for (int i = 0; i < 4; ++i) {
      for (size_t j = 0; j < count; ++j) values[j] = samples[j][i];
      std::sort(values.begin(), values.begin() + count);
      median[i] = percentile(.5);
      variation[i] = percentile(.9) - percentile(.1);
      // Endpoint measurements need all channels stable. During verification,
      // only the highlighted finger must be stable; adjacent fingers may move.
      if (variation[i] > .060000001 && (step < 3 || i == finger_calibration_protocol::Finger(step)))
        return Reject("unstable", i);
    }
    if (step < 3) {
      auto next = widths;
      for (int i = 0; i < 4; ++i) next[i] = std::max(next[i], variation[i]);
      if (step == 0) candidate.rest = median;
      if (step == 1) candidate.closed = median;
      if (step == 2) {
        candidate.open = median;
        int bad = candidate.InvalidFinger(next);
        if (bad >= 0) return Reject("range", bad);
        initial = candidate.Targets(candidate.open);
      }
      widths = next;
    } else {
      const int finger = finger_calibration_protocol::Finger(step);
      const auto curl = candidate.Targets(median);
      if (finger_calibration_protocol::Curl(step)) {
        const float rise = curl[finger] - initial[finger];
        if (rise < .35f - 1e-6f) return Reject("curl", finger);
        // A whole fist does not demonstrate which channel is moving. Two neighbors
        // may move just as much as the highlighted finger (especially the ring).
        bool wholeHand = true;
        unsigned moved = 0;
        for (int i = 0; i < 4; ++i) {
          if (i == finger) continue;
          const float movement = curl[i] - initial[i];
          wholeHand &= movement >= std::max(.30f, .75f * rise) - 1e-6f;
          if (std::abs(i - finger) == 1 && std::abs(movement) > .5f * rise + 1e-6f)
            moved |= 1u << i;
        }
        if (wholeHand) return Reject("wholeHand", finger);
        neighbours |= moved;
        peak = curl[finger];
      } else {
        if (peak - curl[finger] < .25f - 1e-6f || curl[finger] > std::min(.30f, initial[finger] + .20f) + 1e-6f)
          return Reject("return", finger);
        // Relax the next finger before measuring its curl. The others need not be still.
        if (finger_calibration_protocol::LastReturn(step) && finger < 3 && curl[finger+1] > .30f + 1e-6f) return Reject("open", finger+1);
        initial = curl;
      }
    }
    measuring = false;
    ++step;
  }
};

}  // namespace lh::openvr
