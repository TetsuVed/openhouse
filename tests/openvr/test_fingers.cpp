#include <gtest/gtest.h>
#include "openvr/finger_profiles.hpp"
#include "openvr/hand_skeleton.hpp"

using namespace lh::openvr;

namespace {
const FingerProfile profile{{.1,.2,.3,.4}, {.4,.4,.5,.6}, {.8,.7,.8,.9}};

TEST(Fingers, Mapping) {
  EXPECT_EQ(profile.InvalidFinger(), -1);
  EXPECT_EQ(profile.InvalidFinger({0, .07, 0, 0}), 1);
  FingerProfile p = profile;
  p.closed[2] = .5;
  EXPECT_EQ(p.InvalidFinger(), -1);
  EXPECT_EQ(p.InvalidFinger({0, 0, .05, 0}), 2);
  p.closed[2] = .2;
  EXPECT_EQ(p.InvalidFinger(), 2);
  for (int i = 0; i < 4; ++i) {
    auto raw = profile.open;
    float last = 0;
    for (int j = 0; j <= 100; ++j) {
      raw[i] = j / 100.;
      auto curl = profile.Targets(raw);
      EXPECT_GE(curl[i], last);
      EXPECT_LE(curl[i], 1);
      EXPECT_EQ(curl[(i+1)%4], 0);
      last = curl[i];
    }
    EXPECT_EQ(last, 1);
  }
}

TEST(Fingers, Persistence) {
  namespace fs = std::filesystem;
  const auto dir = fs::temp_directory_path() / ("lh-fingers-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  auto path = dir / "index_fingers.json";
  EXPECT_TRUE(ReadFingerProfiles(path).empty());
  auto other = profile;
  other.open[1] = .1;
  ReadFingerProfiles(path, "A", &profile);
  ReadFingerProfiles(path, "B", &other);
  auto restarted = ReadFingerProfiles(path);
  EXPECT_EQ(restarted.at("A"), profile);
  EXPECT_EQ(restarted.at("B"), other);
  ReadFingerProfiles(path, "B");
  fs::create_directory(dir / "index_fingers.json.tmp");
  EXPECT_THROW(ReadFingerProfiles(path, "A"), std::exception);
  EXPECT_EQ(ReadFingerProfiles(path).at("A"), profile);
  fs::remove(dir / "index_fingers.json.tmp");
  for (auto bad : {"{", "{}", "null", R"({"version":2,"controllers":{}})", R"({"version":1,"controllers":{"A":{"open":[]}}})"}) {
    std::ofstream(path) << bad;
    EXPECT_THROW(ReadFingerProfiles(path, "A", &other), std::exception);
    std::string after;
    std::ifstream(path) >> after;
    EXPECT_EQ(after, bad);
  }
  fs::remove_all(dir);
}

TEST(Fingers, ProfileAndDisabledEquivalence) {
  const auto file = std::getenv("LH_HAND_POSES");
  if (!file) GTEST_SKIP();
  for (bool left : {true, false}) {
    HandSkeleton hand, stock;
    std::string error;
    ASSERT_TRUE(hand.Load(file, left, &error));
    ASSERT_TRUE(stock.Load(file, left, &error));
    hand.SetProfile(profile);
    lh::ControllerInput in;
    in.fingerIndex = .1;
    in.fingerMiddle = .7;
    in.fingerRing = .3;
    in.fingerPinky = .65;
    for (int i = 0; i < 40; ++i) {
      in.trigger = in.gripForce = i / 40.;
      in.aTouch = i < 20;
      hand.Update(in, .01);
      stock.Update(in, .01);
      for (bool held : {true, false}) {
        auto a = hand.Current(held), b = stock.Current(held);
        EXPECT_EQ(std::memcmp(a.data(), b.data(), sizeof a), 0);
      }
    }
    hand.SetExperimental(true);
    hand.Update(in, .01);
    EXPECT_FLOAT_EQ(hand.FilteredCurl(0), 0);
    EXPECT_FLOAT_EQ(hand.FilteredCurl(1), 1);
    EXPECT_FLOAT_EQ(hand.FilteredCurl(2), 0);
    EXPECT_FLOAT_EQ(hand.FilteredCurl(3), .5);
    EXPECT_EQ(hand.IndexApproach(), 1);
    hand.SetProfile({});
    hand.Update(in, .01);
    EXPECT_LT(hand.FilteredCurl(1), .8);
  }
}
}  // namespace
