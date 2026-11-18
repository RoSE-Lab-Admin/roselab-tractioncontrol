// software_replay_bag: writes a bag from the slip-ramp scenario (replay_scenario.hpp), replays it
// with replay_bag's library code, and checks the speed scale matches the in-memory replay
// (software_traction_replay) tick for tick. Also checks the output files and the params loader.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "rclcpp/time.hpp"
#include "rosey_traction/bag_replay.hpp"

#include "replay_scenario.hpp"
#include "scenario_bag.hpp"

namespace fs = std::filesystem;
using rosey_traction::RunnerConfig;

namespace
{

constexpr char kMocapTopic[] = "/mocap/rosey/pose";

// traction_node defaults, as the node would load them with no params file.
RunnerConfig defaultRunnerConfig(bool enabled)
{
  auto c = rosey_traction::loadRunnerConfig(
    [](const std::string &, const rclcpp::ParameterValue & def) {return def;});
  c.core.limiter.enabled = enabled;
  return c;
}

class TempDir
{
public:
  TempDir()
  {
    const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    path_ = fs::temp_directory_path() / ("rosey_replay_bag_test_" + std::to_string(stamp));
    fs::create_directories(path_);
  }
  ~TempDir() {std::error_code ec; fs::remove_all(path_, ec);}
  const fs::path & path() const {return path_;}

private:
  fs::path path_;
};

size_t countLines(const fs::path & p)
{
  std::ifstream f(p);
  size_t n = 0;
  std::string line;
  while (std::getline(f, line)) {++n;}
  return n;
}

}  // namespace

TEST(ReplayBag, MatchesInMemoryReplay)
{
  const auto runner_config = defaultRunnerConfig(true);
  const replay::Options opt;
  ASSERT_DOUBLE_EQ(runner_config.rate_hz, opt.rate_hz);
  const auto rows = replay::runSlipRamp(runner_config.core, opt);

  TempDir dir;
  const std::string bag = (dir.path() / "bag").string();
  replay::writeScenarioBag(bag, rows, runner_config.core, opt, kMocapTopic);

  rosey_traction::ReplayOptions ro;
  ro.out_dir = (dir.path() / "out").string();
  ro.mocap_topic = kMocapTopic;
  const auto result = rosey_traction::replayBag(bag, runner_config, ro);

  ASSERT_EQ(result.scale.size(), rows.size());
  double max_diff = 0.0;
  for (size_t k = 0; k < rows.size(); ++k) {
    EXPECT_NEAR(result.t[k], rows[k].t, 1e-9);
    EXPECT_NEAR(result.scale[k], rows[k].scale, 1e-9) << "tick " << k;
    EXPECT_NEAR(result.out_linear_x[k], rows[k].scale * opt.cmd_x, 1e-9) << "tick " << k;
    max_diff = std::max(max_diff, std::abs(result.scale[k] - rows[k].scale));
  }
  // The scenario must actually exercise the limiter.
  double min_k = 1.0;
  for (const auto & r : rows) {min_k = std::min(min_k, r.scale);}
  EXPECT_LT(min_k, 0.5);
  RecordProperty("max_k_difference", std::to_string(max_diff));

  const fs::path out(ro.out_dir);
  EXPECT_EQ(countLines(out / "traction.csv"), 1 + rows.size() * runner_config.core.wheels.size());
  EXPECT_EQ(countLines(out / "mocap.csv"), 1 + rows.size());
  EXPECT_EQ(result.mocap_rows, rows.size());
  EXPECT_TRUE(fs::exists(out / "summary.txt"));
}

TEST(ReplayBag, WithoutMocapAndDeterministic)
{
  const auto runner_config = defaultRunnerConfig(false);
  const replay::Options opt;
  const auto rows = replay::runSlipRamp(runner_config.core, opt);
  TempDir dir;
  const std::string bag = (dir.path() / "bag").string();
  replay::writeScenarioBag(bag, rows, runner_config.core, opt);

  rosey_traction::ReplayOptions ro;
  ro.out_dir = (dir.path() / "out1").string();
  const auto a = rosey_traction::replayBag(bag, runner_config, ro);
  ro.out_dir = (dir.path() / "out2").string();
  const auto b = rosey_traction::replayBag(bag, runner_config, ro);

  // Monitor mode: k stays 1 and the command passes through.
  for (size_t k = 0; k < a.scale.size(); ++k) {
    EXPECT_DOUBLE_EQ(a.scale[k], 1.0);
    EXPECT_DOUBLE_EQ(a.out_linear_x[k], opt.cmd_x);
  }
  EXPECT_FALSE(fs::exists(dir.path() / "out1" / "mocap.csv"));
  std::ifstream f1(dir.path() / "out1" / "traction.csv");
  std::ifstream f2(dir.path() / "out2" / "traction.csv");
  const std::string s1((std::istreambuf_iterator<char>(f1)), std::istreambuf_iterator<char>());
  const std::string s2((std::istreambuf_iterator<char>(f2)), std::istreambuf_iterator<char>());
  EXPECT_FALSE(s1.empty());
  EXPECT_EQ(s1, s2);
}

TEST(ReplayBag, ParamsFromYamlWithOverrides)
{
  std::vector<std::string> unused;
  const auto c = rosey_traction::loadRunnerConfigFromYaml(
    TRACTION_YAML, {"kp=4", "kt_nm_per_a=[1.7, 1.8, 2.0, 1.75]", "enabled=true",
      "torque_source=effort", "not_a_param=1"}, &unused);
  EXPECT_DOUBLE_EQ(c.core.limiter.kp, 4.0);  // integer accepted for a double
  ASSERT_EQ(c.core.wheels.size(), 4u);
  EXPECT_DOUBLE_EQ(c.core.wheels[2].kt, 2.0);
  EXPECT_DOUBLE_EQ(c.core.wheels[3].kt, 1.75);
  EXPECT_TRUE(c.core.limiter.enabled);
  EXPECT_EQ(c.core.torque_source, rosey_traction::TorqueSource::kEffort);
  EXPECT_DOUBLE_EQ(c.core.mass_kg, 16.01);  // from the file
  ASSERT_EQ(unused.size(), 1u);
  EXPECT_EQ(unused[0], "not_a_param");

  EXPECT_THROW(
    rosey_traction::loadRunnerConfigFromYaml(TRACTION_YAML, {"kp=fast"}), std::invalid_argument);
  EXPECT_THROW(
    rosey_traction::loadRunnerConfigFromYaml(TRACTION_YAML, {"k_min=2.0"}), std::invalid_argument);
  EXPECT_THROW(
    rosey_traction::loadRunnerConfigFromYaml(TRACTION_YAML, {"kp"}), std::invalid_argument);
}
