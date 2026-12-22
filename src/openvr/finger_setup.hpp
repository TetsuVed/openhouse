#pragma once
#include <future>
#include <memory>
#include "finger_profiles.hpp"

namespace lh::openvr {

// A mapping change or any failed free-hand submission invalidates the last captured frame.
struct FingerFrame {
  uint64_t sequence = 0;
  double time = -1;

  void Submit(double now, bool captured, bool success) {
    if (!success) time = -1;
    else if (captured) { time = now; ++sequence; }
  }
  bool Fresh(double now) const { return time >= 0 && now >= time && now - time <= .25; }
};

// Driver thread only. The overlay can request transitions, never supply endpoints.
struct FingerSetup {
  using json = nlohmann::json;
  std::string serial;
  uint64_t client = 0, generation = 1;
  double renewed = 0;
  FingerCalibration hold{};

  std::future<FingerSnapshot> write;
  std::shared_ptr<std::atomic_flag> claimed;
  std::string editing;
  uint64_t writer = 0;

  void Persist(const std::filesystem::path& path, FingerEdit edit, uint64_t sender) {
    claimed = std::make_shared<std::atomic_flag>();
    editing = edit.serial;
    writer = sender;
    write = std::async(std::launch::async, [path, edit, flag = claimed] {
      return ReadFingerProfiles(path, &edit, flag.get());
    });
  }

  void Cancel(runtime::FingerSource& source) {
    if (write.valid()) claimed->test_and_set();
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
               runtime::FingerSource& source, const std::filesystem::path& path, const FingerProfiles& profiles,
               FingerFrame& frame) {
    if (!j.contains("generation") || !j.at("generation").is_number_unsigned() || j.at("generation") != generation ||
        !j.contains("serial") || !j.at("serial").is_string() || !j.contains("action")) return false;
    const auto& id = j.at("serial").get_ref<const std::string&>();
    const auto& action = j.at("action");
    if (id.empty() || !sender || (write.valid() && action != "keepAlive" && action != "cancel")) return false;
    if (!client) {
      if (action == "reset" && profiles.count(id) && source.Fingers(id).attached) {
        Persist(path, {id, profiles.at(id), {}}, sender);
        return true;
      } else if (action == "start" && enabled && frame.Fresh(now) && source.SelectFingers(id)) {
        serial = id;
        client = sender;
        renewed = clock;
      } else return false;
      ++generation;
      return true;
    }
    if (client != sender || serial != id || clock < renewed || clock - renewed >= 3) return false;
    if (action == "cancel") {
      if (write.valid() && claimed->test_and_set()) return false;
      Cancel(source);
      return true;
    }
    if (!enabled) return false;
    if (action == "keepAlive") { renewed = clock; return true; }
    if (!j.contains("step") || !j.at("step").is_number_unsigned()) return false;
    // A hold can finish while Start over is in flight. It still targets the same draft.
    if (action == "retry" && (j.at("step") == hold.step || (hold.step && j.at("step") == hold.step - 1))) {
      hold = {};
      ++generation;
    } else if (j.at("step") != hold.step) return false;
    else if (action == "capture" && !hold.measuring && hold.step < hold.kVerified) {
      hold.Begin(now);
    } else if (action == "preview" && hold.step == hold.kVerified && !hold.preview) {
      frame.time = -1;
      hold.preview = true;
    } else if (action == "save" && hold.preview && frame.Fresh(now)) {
      Persist(path, {serial, ProfileFor(profiles, serial), hold.candidate}, sender);
      renewed = clock;
    } else return false;
    return true;
  }

  json Status(const std::string& id, double now, bool saved, bool fileError, const FingerFrame& frame = {}) const {
    json status{{"saved", saved}, {"fileError", fileError}, {"generation", generation}, {"busy", client != 0 || write.valid()}};
    if (id != serial || !client) return status;
    status["step"] = hold.step;
    status["preview"] = hold.preview && frame.Fresh(now);
    status["previewPending"] = hold.preview && !frame.Fresh(now);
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
