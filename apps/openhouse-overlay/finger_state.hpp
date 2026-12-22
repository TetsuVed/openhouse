#pragma once
#include <array>
#include <cmath>
#include <optional>
#include <nlohmann/json.hpp>

namespace openhouse::viewer {

struct FingerState {
  using Joints = std::array<std::array<float, 3>, 25>;
  uint64_t generation = 0, sequence = 0;
  bool busy = false, saved = false, fileError = false, measuring = false, preview = false, haveRaw = false;
  int step = -1, failed = -1, neighbours = 0, count = 0;
  double age = 0, elapsed = 0;
  std::string error, mode;
  std::array<float, 4> raw{}, curl{}, splay{};
  Joints joints{};

  static std::optional<FingerState> Parse(const nlohmann::json& j) {
    try {
      auto bounded = [](const auto& a, auto& out, double min, double max) {
        if (!a.is_array() || a.size() != out.size()) return false;
        for (size_t i = 0; i < out.size(); ++i) {
          if (!a[i].is_number()) return false;
          double x = a[i].template get<double>();
          if (!std::isfinite(x) || x < min || x > max) return false;
          out[i] = float(x);
        }
        return true;
      };
      FingerState f;
      if (!j.at("generation").is_number_unsigned()) return {};
      j.at("generation").get_to(f.generation);
      j.at("saved").get_to(f.saved);
      j.at("fileError").get_to(f.fileError);
      j.at("busy").get_to(f.busy);
      if (j.contains("step")) {
        j.at("step").get_to(f.step);
        j.at("measuring").get_to(f.measuring);
        j.at("preview").get_to(f.preview);
        j.at("elapsed").get_to(f.elapsed);
        j.at("count").get_to(f.count);
        j.at("error").get_to(f.error);
        j.at("failedFinger").get_to(f.failed);
        j.at("neighbours").get_to(f.neighbours);
        if (f.step < 0 || f.step > 11 || f.failed < -1 || f.failed > 3 ||
            !std::isfinite(f.elapsed) || f.elapsed < 0 || f.elapsed > 4) return {};
        if (j.contains("raw")) {
          if (!bounded(j.at("raw"), f.raw, 0, 1)) return {};
          f.haveRaw = true;
        }
      }
      if (j.contains("frame")) {
        const auto& frame = j.at("frame");
        if (!frame.at("sequence").is_number_unsigned()) return {};
        frame.at("sequence").get_to(f.sequence);
        frame.at("age").get_to(f.age);
        frame.at("mode").get_to(f.mode);
        const auto& joints = frame.at("joints");
        if (!std::isfinite(f.age) || f.age < 0 || !joints.is_array() || joints.size() != f.joints.size() ||
            !bounded(frame.at("curl"), f.curl, 0, 1) || !bounded(frame.at("splay"), f.splay, -1, 1)) return {};
        for (size_t i = 0; i < f.joints.size(); ++i)
          if (!bounded(joints[i], f.joints[i], -.5, .5)) return {};
      }
      return f;
    } catch (const nlohmann::json::exception&) { return {}; }
  }
};

}  // namespace openhouse::viewer
