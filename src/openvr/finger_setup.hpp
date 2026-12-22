#pragma once
#include "finger_profiles.hpp"

namespace lh::openvr {

// Driver thread only. The overlay can request transitions, never supply endpoints.
struct FingerSetup {
  using json = nlohmann::json;
  std::string serial;
  uint64_t client = 0, generation = 1;
  double renewed = 0;
  FingerCalibration hold{};

  void Cancel(runtime::FingerSource& source) {
    source.SelectFingers({});
    serial.clear();
    client = 0;
    hold = {};
    ++generation;
  }

  void Poll(runtime::FingerSource& source, double now, double clock, bool connected) {
    if (!client) return;
    runtime::FingerBatch batch;
    if (!connected || clock < renewed || clock - renewed >= 3 || !source.TakeFingers(serial, batch) ||
        batch.overflow || now < hold.last) return Cancel(source);
    for (size_t i = 0; i < batch.count; ++i)
      if (!hold.Receive(batch.reports[i])) return Cancel(source);
    hold.Tick(now);
  }

  bool Command(const json& j, uint64_t sender, double now, double clock, bool enabled,
               runtime::FingerSource& source, const std::filesystem::path& path, FingerProfiles& profiles) {
    if (!j.contains("generation") || !j.at("generation").is_number_unsigned() || j.at("generation") != generation ||
        !j.contains("serial") || !j.at("serial").is_string() || !j.contains("action")) return false;
    const auto& id = j.at("serial").get_ref<const std::string&>();
    const auto& action = j.at("action");
    if (id.empty() || !sender) return false;
    if (!client) {
      if (action == "reset" && profiles.count(id)) {
        profiles = ReadFingerProfiles(path, id);
      } else if (action == "start" && enabled && source.SelectFingers(id)) {
        serial = id;
        client = sender;
        renewed = clock;
      } else return false;
      ++generation;
      return true;
    }
    if (client != sender || serial != id || clock < renewed || clock - renewed >= 3) return false;
    if (action == "cancel") { Cancel(source); return true; }
    if (!enabled) return false;
    if (action == "keepAlive") { renewed = clock; return true; }
    if (!j.contains("step") || !j.at("step").is_number_unsigned() || j.at("step") != hold.step) return false;
    if (action == "retry") {
      hold = {};
      ++generation;
    } else if (action == "capture" && !hold.measuring && hold.step < hold.kVerified) {
      hold.Begin(now);
    } else if (action == "preview" && hold.step == hold.kVerified && !hold.preview) {
      hold.preview = true;
    } else if (action == "save" && hold.preview) {
      profiles = ReadFingerProfiles(path, serial, &hold.candidate);
      Cancel(source);
    } else return false;
    return true;
  }

  json Status(const std::string& id, double now, bool saved, bool fileError) const {
    json status{{"saved", saved}, {"fileError", fileError}, {"generation", generation}, {"busy", client != 0}};
    if (id != serial || !client) return status;
    status["step"] = hold.step;
    status["preview"] = hold.preview;
    status["measuring"] = hold.measuring;
    status["count"] = hold.count;
    status["elapsed"] = hold.measuring ? std::clamp(now - hold.start, 0., 4.) : 0;
    status["error"] = hold.error;
    status["failedFinger"] = hold.failedFinger;
    status["neighbours"] = hold.neighbours;
    if (hold.haveRaw) status["raw"] = hold.raw;
    return status;
  }
};

}  // namespace lh::openvr
