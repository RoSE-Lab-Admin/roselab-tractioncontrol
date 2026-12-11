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

#include "octave_reference.hpp"
#include "replay_scenario.hpp"
#include "scenario_bag.hpp"

namespace fs = std::filesystem;
using rosey_traction::RunnerConfig;

namespace
{

constexpr char kMocapTopic[] = "/mocap/rosey/pose";

// traction_node defaults, as the node would load them with no params file.
RunnerConfig defaultRunnerConfig(bool enabled, const std::string & vehicle = "rosey1")
{
  auto c = rosey_traction::loadRunnerConfig(
    [&vehicle](const std::string & name, const rclcpp::ParameterValue & def) {
      return name == "vehicle" ? rclcpp::ParameterValue(vehicle) : def;
    });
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
  // The scenario gives every wheel the torque of an equal load split and ramps slip to 0.6, below
  // the mlss_hopkins knee (about 0.65). FitRosey's front-heavy split sets a lower rear limit, so
  // the rear wheels go over it and the limiter acts; with rosey1's even split it would not.
  const auto runner_config = defaultRunnerConfig(true, "fitrosey_urdf");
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
  EXPECT_DOUBLE_EQ(c.core.mass_kg, 16.01);  // from the file (vehicle rosey1)
  ASSERT_EQ(unused.size(), 1u);
  EXPECT_EQ(unused[0], "not_a_param");

  EXPECT_THROW(
    rosey_traction::loadRunnerConfigFromYaml(TRACTION_YAML, {"kp=fast"}), std::invalid_argument);
  EXPECT_THROW(
    rosey_traction::loadRunnerConfigFromYaml(TRACTION_YAML, {"k_min=2.0"}), std::invalid_argument);
  EXPECT_THROW(
    rosey_traction::loadRunnerConfigFromYaml(TRACTION_YAML, {"kp"}), std::invalid_argument);
}

TEST(ReplayBag, SoilSetFromYaml)
{
  using rosey_traction::GrouserPassive;
  using rosey_traction::Params;
  using rosey_traction::PressureForm;
  // Default: mlss_hopkins with the grouser force (Ayo, 2026-11-28); the file equals the built-in set.
  std::vector<std::string> unused;
  auto c = rosey_traction::loadRunnerConfigFromYaml(TRACTION_YAML, {}, &unused);
  EXPECT_TRUE(unused.empty());  // every soil_sets entry in the file is read
  const Params h = *rosey_traction::soilSet("mlss_hopkins");
  EXPECT_EQ(c.soil_set, "mlss_hopkins");
  EXPECT_EQ(c.core.model.pressure_form, PressureForm::kReece);
  EXPECT_TRUE(c.core.model.use_theta_prime);
  EXPECT_EQ(c.core.model.grouser_passive, GrouserPassive::kDrawbarAndTorque);
  EXPECT_DOUBLE_EQ(c.core.model.kappa, h.kappa);
  EXPECT_DOUBLE_EQ(c.core.model.rho, h.rho);
  EXPECT_DOUBLE_EQ(c.core.model.n0, h.n0);
  EXPECT_DOUBLE_EQ(c.core.model.n1, h.n1);
  EXPECT_DOUBLE_EQ(c.core.model.c, h.c);
  EXPECT_DOUBLE_EQ(c.core.model.phi, h.phi);
  EXPECT_DOUBLE_EQ(c.core.model.K, h.K);
  EXPECT_DOUBLE_EQ(c.core.model.c1, h.c1);
  EXPECT_DOUBLE_EQ(c.core.model.c2, h.c2);

  // ding_wh2 by name: identical to the Octave soil, force off without a second switch.
  c = rosey_traction::loadRunnerConfigFromYaml(
    TRACTION_YAML, {"soil_set=ding_wh2", "use_theta_prime=false"});
  const Params d = test_ref::octaveParams();
  const Params & m = c.core.model;
  EXPECT_EQ(c.soil_set, "ding_wh2");
  EXPECT_EQ(m.pressure_form, PressureForm::kBekker);
  EXPECT_EQ(m.grouser_passive, GrouserPassive::kOff);
  EXPECT_FALSE(m.use_theta_prime);
  EXPECT_DOUBLE_EQ(m.kc, d.kc);
  EXPECT_DOUBLE_EQ(m.kphi, d.kphi);
  EXPECT_DOUBLE_EQ(m.n0, d.n0);
  EXPECT_DOUBLE_EQ(m.n1, d.n1);
  EXPECT_DOUBLE_EQ(m.c, d.c);
  EXPECT_DOUBLE_EQ(m.phi, d.phi);
  EXPECT_DOUBLE_EQ(m.K, d.K);
  EXPECT_DOUBLE_EQ(m.c1, d.c1);
  EXPECT_DOUBLE_EQ(m.c2, d.c2);
  EXPECT_DOUBLE_EQ(m.b, d.b);

  // One value of a set overridden.
  c = rosey_traction::loadRunnerConfigFromYaml(
    TRACTION_YAML, {"soil_sets.mlss_hopkins.K=0.02",
      "soil_sets.mlss_hopkins.grouser_passive=drawbar"});
  EXPECT_DOUBLE_EQ(c.core.model.K, 0.02);
  EXPECT_EQ(c.core.model.grouser_passive, GrouserPassive::kDrawbar);

  EXPECT_THROW(
    rosey_traction::loadRunnerConfigFromYaml(TRACTION_YAML, {"soil_set=mlss"}),
    std::invalid_argument);
  EXPECT_THROW(
    rosey_traction::loadRunnerConfigFromYaml(
      TRACTION_YAML, {"soil_sets.ding_wh2.pressure_form=wong"}), std::invalid_argument);
  EXPECT_THROW(
    rosey_traction::loadRunnerConfigFromYaml(
      TRACTION_YAML, {"soil_sets.mlss_hopkins.grouser_passive=on"}), std::invalid_argument);
  // ding_wh2 has no density, so the grouser force is refused there.
  EXPECT_THROW(
    rosey_traction::loadRunnerConfigFromYaml(
      TRACTION_YAML, {"soil_set=ding_wh2", "soil_sets.ding_wh2.grouser_passive=drawbar"}),
    std::invalid_argument);
}

TEST(ReplayBag, VehicleFromYaml)
{
  std::vector<std::string> unused;
  auto c = rosey_traction::loadRunnerConfigFromYaml(TRACTION_YAML, {}, &unused);
  EXPECT_TRUE(unused.empty());
  EXPECT_EQ(c.vehicle, "rosey1");   // Rosey 1 (Ayo, 2026-12-11), Hopkins Section 5.3.1
  EXPECT_DOUBLE_EQ(c.core.mass_kg, 16.01);
  EXPECT_DOUBLE_EQ(c.core.model.r, 0.1515);
  EXPECT_DOUBLE_EQ(c.core.model.rs(), 0.1515 + 0.5 * 0.013);   // r_s and R_j follow r
  EXPECT_DOUBLE_EQ(c.core.wheelbase_m, 0.3747);
  EXPECT_DOUBLE_EQ(c.core.com_x_from_rear_axle_m, 0.18735);
  EXPECT_DOUBLE_EQ(c.core.com_height_m, 0.2209);
  EXPECT_FALSE(c.core.load_transfer);
  EXPECT_EQ(c.core.model.n_grousers, 18);
  ASSERT_EQ(c.core.wheels.size(), 4u);
  EXPECT_TRUE(c.core.wheels[0].front);
  EXPECT_TRUE(c.core.wheels[1].front);
  EXPECT_FALSE(c.core.wheels[2].front);
  EXPECT_FALSE(c.core.wheels[3].front);
  // The file's preset values equal the built-in ones, for every preset.
  for (const auto & name : rosey_traction::vehiclePresetNames()) {
    const auto u = *rosey_traction::vehiclePreset(name);
    const auto f = rosey_traction::loadRunnerConfigFromYaml(TRACTION_YAML, {"vehicle=" + name});
    EXPECT_DOUBLE_EQ(u.mass_kg, f.core.mass_kg) << name;
    EXPECT_DOUBLE_EQ(u.wheel_r, f.core.model.r) << name;
    EXPECT_DOUBLE_EQ(u.wheelbase_m, f.core.wheelbase_m) << name;
    EXPECT_DOUBLE_EQ(u.com_x_from_rear_axle_m, f.core.com_x_from_rear_axle_m) << name;
    EXPECT_DOUBLE_EQ(u.com_height_m, f.core.com_height_m) << name;
  }
  c = rosey_traction::loadRunnerConfigFromYaml(TRACTION_YAML, {"vehicle=fitrosey_urdf"});
  EXPECT_DOUBLE_EQ(c.core.mass_kg, 14.676);
  EXPECT_DOUBLE_EQ(c.core.com_x_from_rear_axle_m, 0.2279);

  c = rosey_traction::loadRunnerConfigFromYaml(
    TRACTION_YAML, {"vehicle=rosey_dataset_2025", "load_transfer=true"});
  EXPECT_EQ(c.vehicle, "rosey_dataset_2025");
  EXPECT_DOUBLE_EQ(c.core.mass_kg, 16.01);
  EXPECT_DOUBLE_EQ(c.core.model.r, 0.1515);
  EXPECT_DOUBLE_EQ(c.core.com_x_from_rear_axle_m, 0.3747 / 2.0);
  EXPECT_DOUBLE_EQ(c.core.com_height_m, 0.2209);   // Hopkins Section 5.3.1
  EXPECT_DOUBLE_EQ(c.core.wheelbase_m, 0.3747);
  EXPECT_TRUE(c.core.load_transfer);

  EXPECT_THROW(
    rosey_traction::loadRunnerConfigFromYaml(TRACTION_YAML, {"vehicle=rosey"}),
    std::invalid_argument);
  EXPECT_THROW(
    rosey_traction::loadRunnerConfigFromYaml(
      TRACTION_YAML, {"joint_axles=[front, front, front, front]"}), std::invalid_argument);
}

TEST(ReplayBag, CurrentGuardSettingsFromYaml)
{
  const auto c = rosey_traction::loadRunnerConfigFromYaml(TRACTION_YAML, {});
  EXPECT_DOUBLE_EQ(c.core.current_max_a, 15.0);
  EXPECT_DOUBLE_EQ(c.core.current_hold_s, 0.5);
  const auto d = rosey_traction::loadRunnerConfigFromYaml(
    TRACTION_YAML, {"current_max_a=12", "current_hold_s=0.3"});
  EXPECT_DOUBLE_EQ(d.core.current_max_a, 12.0);
  EXPECT_DOUBLE_EQ(d.core.current_hold_s, 0.3);
  EXPECT_THROW(
    rosey_traction::loadRunnerConfigFromYaml(TRACTION_YAML, {"current_max_a=3"}),
    std::invalid_argument);   // below dig_in_current_a
}

TEST(ReplayBag, RunnerSendsZeroOnLatchedDigIn)
{
  const auto cfg = rosey_traction::loadRunnerConfigFromYaml(
    TRACTION_YAML, {"enabled=true", "dig_in_stop=true"});
  rosey_traction::TractionRunner runner(cfg);
  geometry_msgs::msg::TwistStamped cmd;
  cmd.twist.linear.x = 0.2;
  double angle = 0.0;
  rosey_traction::TickResult r;
  for (int k = 0; k < 25; ++k) {   // 2.5 s at 10 Hz, 5 A on every wheel
    const rclcpp::Time now(1'000'000'000LL + k * 100'000'000LL, RCL_ROS_TIME);
    angle += 0.3;
    control_msgs::msg::DynamicJointState js;
    for (const auto & w : cfg.core.wheels) {
      js.joint_names.push_back(w.joint_name);
      control_msgs::msg::InterfaceValue iv;
      iv.interface_names = {"position", "velocity", "current"};
      iv.values = {angle, 3.0, 5.0};
      js.interface_values.push_back(iv);
    }
    runner.onJointStates(js, now);
    runner.onCmd(cmd, now);
    r = runner.tick(now, 0.1);
  }
  EXPECT_TRUE(r.output.stop);
  EXPECT_EQ(r.cmd.twist.linear.x, 0.0);
  const auto state = rosey_traction::makeStateMsg(r.output, true);
  EXPECT_TRUE(state.dig_in);
  EXPECT_TRUE(state.dig_in_stop);
}

// um7_driver with tf_ned_to_enu publishes the UM7's NED quaternion (a b c d) reordered as
// w = c, x = b, y = -d, z = a. imu_orientation "um7_enu" must give the true tilt and the REP-103
// pitch (nose down positive); taken as published ("standard") the same message reads as tipped
// by about the heading angle.
TEST(ReplayBag, RunnerUndoesUm7EnuQuaternion)
{
  const double roll = -3.0 * M_PI / 180.0, pitch_up = 10.0 * M_PI / 180.0;  // NED: nose up
  const double yaw = 70.0 * M_PI / 180.0;
  const double cr = std::cos(roll / 2), sr = std::sin(roll / 2);
  const double cp = std::cos(pitch_up / 2), sp = std::sin(pitch_up / 2);
  const double cy = std::cos(yaw / 2), sy = std::sin(yaw / 2);
  const double a = cr * cp * cy + sr * sp * sy, b = sr * cp * cy - cr * sp * sy;
  const double c = cr * sp * cy + sr * cp * sy, d = cr * cp * sy - sr * sp * cy;
  sensor_msgs::msg::Imu imu;
  imu.orientation.w = c;
  imu.orientation.x = b;
  imu.orientation.y = -d;
  imu.orientation.z = a;
  const rclcpp::Time now(1'000'000'000LL, RCL_ROS_TIME);

  auto run = [&](const std::string & mode) {
      const auto cfg = rosey_traction::loadRunnerConfigFromYaml(
        TRACTION_YAML, {"imu_orientation=" + mode});
      EXPECT_EQ(cfg.imu_orientation, mode);
      rosey_traction::TractionRunner runner(cfg);
      runner.onImu(imu, now);
      return runner.tick(now, 0.0).input;
    };
  const auto fixed = run("um7_enu");
  EXPECT_TRUE(fixed.imu_fresh);
  EXPECT_NEAR(fixed.tilt_cos, std::cos(roll) * std::cos(pitch_up), 1e-9);
  EXPECT_NEAR(fixed.pitch, -pitch_up, 1e-9);   // REP-103: nose up is negative
  // the bug this option fixes: taken as published, the tilt read is about the heading
  EXPECT_NEAR(run("standard").tilt_cos, std::cos(yaw), 0.05);

  EXPECT_EQ(rosey_traction::loadRunnerConfigFromYaml(TRACTION_YAML, {}).imu_orientation,
    "um7_enu");
  EXPECT_THROW(
    rosey_traction::loadRunnerConfigFromYaml(TRACTION_YAML, {"imu_orientation=ned"}),
    std::invalid_argument);
}
