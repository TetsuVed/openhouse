#pragma once
#include <fstream>
#include <map>
#include <nlohmann/json.hpp>
#include "finger_calibration.hpp"
#include "platform/platform.hpp"

namespace lh::openvr {

// Shared with driver settings. An unreadable existing file must never become an empty one.
template<class Change>
void UpdateJsonFile(const std::filesystem::path& path, Change change) {
  using nlohmann::json;
  json file;
  if (std::filesystem::exists(path)) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot open settings");
    file = json::parse(in);
    if (in.bad() || !file.is_object()) throw std::runtime_error("invalid settings");
  }
  if (!change(file)) return;
  std::filesystem::create_directories(path.parent_path());
  auto temp = path;
  temp += ".tmp";
  {
    std::ofstream out(temp);
    out << file.dump(2) << "\n";
    out.close();
    if (!out) throw std::runtime_error("cannot write temporary settings");
  }
  platform::ReplaceFile(temp, path);
}

using FingerProfiles = std::map<std::string, FingerProfile>;

// Load, or edit one serial and return the committed snapshot. Throws before replacement on bad data.
inline FingerProfiles ReadFingerProfiles(const std::filesystem::path& path, const std::string& serial = {},
                                         const FingerProfile* save = nullptr) {
  using nlohmann::json;
  FingerProfiles result;
  UpdateJsonFile(path, [&](json& file) {
    if (file.is_null()) file = {{"version", 1}, {"controllers", json::object()}};
    if (!file.at("version").is_number_integer() || file.at("version") != 1 || !file.at("controllers").is_object())
      throw std::runtime_error("invalid finger profile file");
    auto& controllers = file.at("controllers");
    for (const auto& [id, entry] : controllers.items()) {
      auto values = [&](const char* name) {
        const auto& v = entry.at(name);
        if (!v.is_array() || v.size() != 4 || !std::all_of(v.begin(), v.end(), [](auto& n) { return n.is_number(); }))
          throw std::runtime_error("invalid finger readings");
        return v.get<FingerValues>();
      };
      FingerProfile p{values("open"), values("rest"), values("closed")};
      if (id.empty() || p.InvalidFinger() >= 0) throw std::runtime_error("invalid finger profile");
      result.emplace(id, p);
    }
    if (serial.empty()) return false;
    if (save) {
      if (save->InvalidFinger() >= 0) throw std::runtime_error("invalid finger profile");
      controllers[serial] = {{"open", save->open}, {"rest", save->rest}, {"closed", save->closed}};
      result[serial] = *save;
    } else {
      if (!result.erase(serial)) throw std::runtime_error("missing finger profile");
      controllers.erase(serial);
    }
    return true;
  });
  return result;
}

}  // namespace lh::openvr
