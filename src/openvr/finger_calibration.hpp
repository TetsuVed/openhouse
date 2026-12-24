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
  std::array<float, 4> initial{}, baseline{};
  float peak = 0.f;
  // Verification only: never feed these values back into calibrated endpoints or the solver.
  std::array<float, 4> excursion{};
  std::array<FingerValues, 4> coupling{};
  float firstRise = 0, firstFall = 0;
  std::array<float, 4> firstExcursion{};
  const char* pendingError = "sparse";
  int pendingFinger = -1;
  int step = 0, failedFinger = -1;
  unsigned neighbours = 0;
  const char* error = "";
  bool baselineObserved = false;
  bool measuring = false, haveRaw = false, preview = false, ignoreTriggerTouch = false;
  size_t count = 0;
  double start = 0, first = 0, last = 0, rawTime = 0;
  uint64_t sequence = 0;
  std::array<FingerValues, 1024> samples;
  std::array<double, 1024> times{};

  void Begin(double now) {
    measuring = true;
    error = "";
    failedFinger = -1;
    count = 0;
    baseline = initial;
    baselineObserved = false;
    pendingError = "sparse";
    pendingFinger = -1;
    start = now;
  }

  void Reject(const char* reason, int finger = -1) {
    error = reason;
    failedFinger = finger;
    measuring = false;
  }

  void Tick(double now) {
    if (measuring && now - start >= 4) Reject(pendingError, pendingFinger);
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
    // Only reference poses use a blind settling period. Verification begins with
    // the movement cue, so early real reports are not lost on quiet controllers.
    if (!measuring || r.time < start || (step < 3 && r.time - start < .3 - 1e-9)) return true;
    if (r.time - start > 4) Reject(pendingError, pendingFinger);
    else if (r.triggerUnknown || !UnitReading(r.trigger) || r.trigger > .05 || r.click) Reject("trigger");
    else if (r.sequence) {
      // Only A1 reports refresh trigger touch and grip force.
      if (step == 2 && r.triggerTouch && !ignoreTriggerTouch) Reject("trigger");
      else if (!UnitReading(r.grip) || r.grip > .35) Reject("grip");
      else if (!haveRaw || count == samples.size()) Reject("invalid");
      else {
        if (step >= 3 && step < kVerified && finger_calibration_protocol::Curl(step)) {
          const int finger = finger_calibration_protocol::Finger(step);
          const auto pose = candidate.Targets(raw);
          // Let the next finger relax on its own step, not during its neighbor's return.
          // An actual open observation also refreshes the baseline before each curl.
          if (pose[finger] <= .30f && !baselineObserved &&
              (baseline[finger] > .30f || pose[finger] <= baseline[finger] + .10f)) {
            baselineObserved = true;
            baseline = pose;
            // Preserve a newly observed open start across a localized retry.
            if (initial[finger] > .30f) initial = pose;
            count = 0;
          }
          if (baseline[finger] > .30f) {
            pendingError = "open"; pendingFinger = finger;
            count = 0;
            return true;
          }
        }
        times[count] = r.time;
        samples[count++] = raw;
        // A sparse verification can use two independent, agreeing observations
        // separated by half a second; reference endpoints still require five.
        const size_t minimum = step < 3 ? 5 : 2;
        if (count >= minimum && r.time - times[0] >= .5 - 1e-9) {
          // Use the most recent window spanning at least half a second, retaining
          // enough distinct reports. Never synthesize samples from cached state.
          size_t from = 0;
          while (count - from > minimum && r.time - times[from+1] >= .5 - 1e-9) ++from;
          if (from) {
            std::move(samples.begin()+from, samples.begin()+count, samples.begin());
            std::move(times.begin()+from, times.begin()+count, times.begin());
            count -= from;
          }
          first = times[0];
          Finish();
        }
      }
    }
    return true;
  }

 private:
  void Wait(const char* reason, int finger) {
    pendingError = reason;
    pendingFinger = finger;
  }

  void Finish() {
    if (step >= kVerified) return Reject("invalid");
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
      variation[i] = count == 2 ? values[1] - values[0] : percentile(.9) - percentile(.1);
      // Endpoint measurements need all channels stable. During verification,
      // only the highlighted finger must be stable; adjacent fingers may move.
      if (variation[i] > .060000001 && (step < 3 || i == finger_calibration_protocol::Finger(step)))
        return Wait("unstable", i);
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
      const bool second = (step - 3) % 4 >= 2;
      if (finger_calibration_protocol::Curl(step)) {
        const float rise = curl[finger] - baseline[finger];
        // Every cycle must demonstrate motion, and the pair must meet the original
        // excursion criterion on average. A weak first cycle needs a stronger second.
        if (rise < .25f - 1e-6f || (second && rise + firstRise < .70f - 1e-6f))
          return Wait("curl", finger);
        bool wholeHand = true;
        for (int i = 0; i < 4; ++i) {
          if (i == finger) continue;
          wholeHand &= curl[i] - baseline[i] >= std::max(.30f, .75f * rise) - 1e-6f;
        }
        if (wholeHand) return Wait("wholeHand", finger);
        for (int i = 0; i < 4; ++i) excursion[i] = curl[i] - baseline[i];
        if (!second) {
          firstRise = rise;
          firstExcursion = excursion;
        }
        peak = curl[finger];
        initial = baseline;
      } else {
        const float fall = peak - curl[finger];
        if (fall < .20f - 1e-6f || curl[finger] > std::min(.30f, initial[finger] + .20f) + 1e-6f ||
            (second && fall + firstFall < .50f - 1e-6f))
          return Wait("return", finger);
        if (!second) firstFall = fall;
        else {
          // Combine paired, normalized excursions, not time-aligned waveforms.
          // These ratios describe co-movement, not proof of electrical interference.
          for (int i = 0; i < 4; ++i) {
            coupling[finger][i] = .5 * (firstExcursion[i] / firstRise + excursion[i] / excursion[finger]);
            if (std::abs(i - finger) == 1 && std::abs(coupling[finger][i]) > .5)
              neighbours |= 1u << i;
          }
        }
        initial = curl;
      }
    }
    measuring = false;
    ++step;
  }
};

}  // namespace lh::openvr
