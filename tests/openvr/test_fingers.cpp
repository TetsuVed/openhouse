#include <gtest/gtest.h>
#include "openvr/finger_setup.hpp"
#include "finger_state.hpp"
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
TEST(Fingers, VerifyFromPreviousReturnAndRejectTriggerOnlyChanges) {
  FingerCalibration c{};
  c.candidate = profile;
  c.step = 3;
  lh::runtime::FingerReport r{};
  auto hold = [&](FingerValues p) {
    c.Begin(r.time);
    r.proximity = p;
    for (int i = 0; i < 5; ++i) {
      r.time += .3;
      ++r.sequence;
      ASSERT_TRUE(c.Receive(r));
    }
  };
  hold({.1, .4, .8, .9});
  EXPECT_EQ(c.neighbours, 2u);
  hold({.4, .7, .8, .9});
  EXPECT_STREQ(c.error, "return");
  hold({.8, .5, .8, .9});
  hold({.8, .4, .8, .9}); // 0.6 to 0.4, insufficient despite absolute curl
  EXPECT_STREQ(c.error, "lift");
  hold({.8, .2, .8, .9});
  hold({.8, .5, .8, .9});
  EXPECT_EQ(c.step, 7);
  c.Begin(r.time);
  r.time += .4;
  r.sequence = 0;
  r.trigger = .06;
  ASSERT_TRUE(c.Receive(r));
  EXPECT_STREQ(c.error, "trigger");
  c.Begin(r.time);
  r.time += .4;
  r.trigger = .05;
  r.grip = .36;
  ASSERT_TRUE(c.Receive(r));
  EXPECT_STREQ(c.error, "grip");
}

struct Source : lh::runtime::FingerSource {
  bool attached = true;
  bool SelectFingers(const std::string&) override { return attached; }
  bool TakeFingers(const std::string&, lh::runtime::FingerBatch& batch) override {
    batch.count = 0;
    return attached;
  }
};

TEST(Fingers, LeaseAndTransitions) {
  Source source;
  FingerSetup setup;
  FingerProfiles profiles;
  auto command = [&](const char* action, uint64_t client = 1, uint64_t generation = 0) {
    return setup.Command({{"action", action}, {"serial", "A"}, {"generation", generation ? generation : setup.generation},
                          {"step", unsigned(setup.hold.step)}}, client, 1, 1, true, source, {}, profiles);
  };
  for (int step = 0; step <= 11; ++step) {
    ASSERT_TRUE(command("start"));
    EXPECT_FALSE(command("start", 2));
    EXPECT_FALSE(command("capture", 2));
    EXPECT_FALSE(command("preview"));
    EXPECT_FALSE(command("save"));
    EXPECT_FALSE(command("cancel", 1, setup.generation-1));
    setup.hold.step = step;
    EXPECT_TRUE(command("cancel"));
    EXPECT_FALSE(setup.client);
  }
  ASSERT_TRUE(command("start"));
  ASSERT_TRUE(command("capture"));
  EXPECT_FALSE(command("capture"));
  EXPECT_TRUE(command("retry"));
  EXPECT_FALSE(setup.hold.measuring);
  setup.hold.step = 11;
  ASSERT_TRUE(command("preview"));
  setup.Poll(source, 2, 4, true);
  EXPECT_FALSE(setup.client);
  EXPECT_FALSE(setup.hold.preview);
  ASSERT_TRUE(command("start"));
  source.attached = false;
  setup.Poll(source, 2, 2, true);
  EXPECT_FALSE(setup.client);
}

TEST(Fingers, CaptureThroughSaveAndReset) {
  namespace fs = std::filesystem;
  auto dir = fs::temp_directory_path() / ("lh-setup-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  auto path = dir / "index_fingers.json";
  Source source;
  FingerSetup setup;
  FingerProfiles profiles;
  lh::runtime::FingerReport r{};
  auto command = [&](const char* action) {
    return setup.Command({{"action",action},{"generation",setup.generation},{"serial","B"},{"step",unsigned(setup.hold.step)}},
                         1, r.time, r.time, true, source, path, profiles);
  };
  ASSERT_TRUE(command("start"));
  for (int step = 0; step < 11; ++step) {
    ASSERT_EQ(setup.hold.step, step);
    ASSERT_TRUE(command("keepAlive"));
    ASSERT_TRUE(command("capture"));
    r.proximity = step == 0 ? profile.rest : step == 1 ? profile.open : profile.closed;
    if (step >= 3 && step % 2) r.proximity[(step-3)/2] = profile.open[(step-3)/2];
    for (int i = 0; i < 6; ++i) {
      r.time += .2;
      ++r.sequence;
      ASSERT_TRUE(setup.hold.Receive(r));
    }
  }
  ASSERT_TRUE(command("preview"));
  ASSERT_TRUE(profiles.empty());
  ASSERT_TRUE(command("save"));
  EXPECT_EQ(ReadFingerProfiles(path).at("B"), profile);
  EXPECT_FALSE(command("save"));
  ASSERT_TRUE(command("reset"));
  EXPECT_TRUE(ReadFingerProfiles(path).empty());
  fs::remove_all(dir);
}

TEST(Fingers, TelemetryGeometryAndMalformedFrames) {
  using openhouse::viewer::FingerState;
  EXPECT_FALSE(FingerState::Parse({}));
  const auto file = std::getenv("LH_HAND_POSES");
  if (!file) GTEST_SKIP();
  FingerSetup setup;
  auto status = setup.Status("A", 0, false, false);
  EXPECT_EQ(FingerState::Parse(status)->sequence, 0u);
  for (bool left : {true, false}) {
    HandSkeleton hand;
    std::string error;
    ASSERT_TRUE(hand.Load(file, left, &error));
    hand.SetExperimental(true);
    lh::ControllerInput in;
    in.trigger = .6;
    in.aTouch = true;
    hand.Update(in, .01);
    HandSkeleton::Joints joints;
    auto bones = hand.Current(false, &joints);
    auto& frame = status["frame"];
    frame = {{"sequence", 1u}, {"age", .05}, {"mode", "experimental"}, {"curl", FingerValues{}},
             {"splay", FingerValues{}}, {"joints", joints}};
    auto decoded = FingerState::Parse(nlohmann::json::parse(status.dump()));
    ASSERT_TRUE(decoded);
    for (int i = 0; i < 5; ++i)
      for (int k = 0; k < 3; ++k)
        EXPECT_NEAR(decoded->joints[4+5*i][k], bones[26+i].position.v[k] - bones[1].position.v[k], 1e-6);
    frame["joints"][0] = {1, 2};
    EXPECT_FALSE(FingerState::Parse(status));
    frame["joints"] = joints;
    frame["curl"][0] = nullptr;
    EXPECT_FALSE(FingerState::Parse(status));
  }
}
}  // namespace
