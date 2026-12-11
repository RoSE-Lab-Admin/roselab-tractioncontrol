#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "rosey_traction/slip_table_lookup.hpp"
#include "rosey_traction/traction_core.hpp"

#include "octave_reference.hpp"

using rosey_traction::CoreConfig;
using rosey_traction::CycleInput;
using rosey_traction::CycleOutput;
using rosey_traction::TorqueSource;
using rosey_traction::TractionCore;
using rosey_traction::WheelInput;

namespace
{

CoreConfig makeConfig(bool enabled = false)
{
  CoreConfig c;
  for (const char * name : {"front_left_wheel_joint", "front_right_wheel_joint",
      "back_left_wheel_joint", "back_right_wheel_joint"})
  {
    c.wheels.push_back({name, 1.77, 0.15, std::string(name).rfind("front", 0) == 0});
  }
  // The Octave reference rover, set explicitly: equal split, r = 0.1515 m.
  c.model = test_ref::octaveParams();
  c.mass_kg = test_ref::kMassKg;
  c.gravity = test_ref::kGravity;
  c.wheelbase_m = test_ref::kWheelbase;
  c.com_x_from_rear_axle_m = test_ref::kComFromRear;
  c.limiter.enabled = enabled;
  return c;
}

double wheelLoad(const CoreConfig & c) {return c.mass_kg * c.gravity / 4.0;}

// Motor current that produces the model torque at slip s for the default load.
double currentForSlip(const CoreConfig & c, double s)
{
  const auto t = rosey_traction::torqueAt(wheelLoad(c), s, c.model);
  EXPECT_TRUE(t.has_value());
  return *t / c.wheels[0].kt + c.wheels[0].i0;
}

CycleInput makeInput(double omega, double current)
{
  CycleInput in;
  in.wheels.assign(4, WheelInput{true, omega, current});
  in.joints_fresh = true;
  in.joints_new = true;
  in.imu_fresh = true;
  in.tilt_cos = 1.0;
  in.pitch = 0.0;
  in.have_command = true;
  in.cmd_angular_z = 0.0;
  in.dt = 0.1;
  return in;
}

bool hasWarning(const CycleOutput & out, const std::string & text)
{
  for (const auto & w : out.warnings) {
    if (w.find(text) != std::string::npos) {return true;}
  }
  return false;
}

}  // namespace

TEST(TractionCore, ConfigValidates)
{
  EXPECT_EQ(makeConfig().validate(), "");
  auto c = makeConfig();
  c.wheels[2].kt = 0.0;
  EXPECT_NE(c.validate(), "");
  c = makeConfig();
  c.wheels.clear();
  EXPECT_NE(c.validate(), "");
}

TEST(TractionCore, MockZeroCurrentGivesNoEstimate)
{
  // Mock hardware reports current = 0: no torque, so no estimate, and nothing breaks.
  TractionCore core(makeConfig());
  for (int i = 0; i < 3; ++i) {
    auto in = makeInput(1.0, 0.0);
    in.wheels[0].omega += 0.01 * i;  // keep it from looking frozen
    const auto out = core.step(in);
    ASSERT_EQ(out.wheels.size(), 4u);
    for (const auto & w : out.wheels) {
      EXPECT_FALSE(w.estimate_valid);
      EXPECT_TRUE(std::isnan(w.slip_est));
      EXPECT_FALSE(w.limiting);
      EXPECT_DOUBLE_EQ(w.torque, 0.0);
    }
    EXPECT_TRUE(std::isnan(out.error));
    EXPECT_DOUBLE_EQ(out.scale, 1.0);
    EXPECT_EQ(out.status(), "ok");
  }
}

TEST(TractionCore, NonFiniteTelemetryGivesNoEstimate)
{
  TractionCore core(makeConfig());
  auto in = makeInput(1.0, std::nan(""));
  in.wheels[1].omega = std::nan("");
  in.wheels[1].current = 2.0;
  const auto out = core.step(in);
  for (const auto & w : out.wheels) {EXPECT_FALSE(w.estimate_valid);}
  EXPECT_DOUBLE_EQ(out.scale, 1.0);
}

TEST(TractionCore, RecoversSlipFromCurrent)
{
  const auto c = makeConfig();
  const double s_max = rosey_traction::sMax(wheelLoad(c));
  ASSERT_GT(s_max, 0.1);
  const double s_true = 0.5 * s_max;
  TractionCore core(c);
  const auto out = core.step(makeInput(1.0, currentForSlip(c, s_true)));
  for (const auto & w : out.wheels) {
    ASSERT_TRUE(w.estimate_valid) << w.joint_name;
    EXPECT_NEAR(w.slip_est, s_true, 0.005);
    EXPECT_NEAR(w.load, wheelLoad(c), 1e-9);
    EXPECT_NEAR(w.s_max, s_max, 1e-12);
    EXPECT_TRUE(std::isfinite(w.t_max));
    EXPECT_FALSE(w.limiting);
  }
  EXPECT_LT(out.error, 0.0);
  EXPECT_EQ(out.status(), "ok");
}

TEST(TractionCore, MonitorModeFlagsLimitingButKeepsScaleOne)
{
  const auto c = makeConfig(false);
  const double s_high = rosey_traction::sMax(wheelLoad(c)) + 0.1;
  TractionCore core(c);
  CycleOutput out;
  for (int i = 0; i < 20; ++i) {
    auto in = makeInput(1.0 + 0.001 * i, currentForSlip(c, s_high));
    out = core.step(in);
  }
  EXPECT_TRUE(out.wheels[0].estimate_valid);
  EXPECT_TRUE(out.wheels[0].limiting);
  EXPECT_GT(out.error, 0.0);
  EXPECT_DOUBLE_EQ(out.scale, 1.0);
}

TEST(TractionCore, EnabledLimiterReducesScale)
{
  const auto c = makeConfig(true);
  const double s_high = rosey_traction::sMax(wheelLoad(c)) + 0.1;
  TractionCore core(c);
  const auto out = core.step(makeInput(1.0, currentForSlip(c, s_high)));
  EXPECT_LT(out.scale, 1.0);
  EXPECT_GE(out.scale, c.limiter.k_min);
}

TEST(TractionCore, TurningBypassesAndResets)
{
  const auto c = makeConfig(true);
  const double s_high = rosey_traction::sMax(wheelLoad(c)) + 0.1;
  TractionCore core(c);
  core.step(makeInput(1.0, currentForSlip(c, s_high)));
  ASSERT_GT(core.limiter().integral(), 0.0);
  auto in = makeInput(1.001, currentForSlip(c, s_high));
  in.cmd_angular_z = -0.5;
  const auto out = core.step(in);
  EXPECT_TRUE(out.bypass_turning);
  EXPECT_DOUBLE_EQ(out.scale, 1.0);
  EXPECT_DOUBLE_EQ(core.limiter().integral(), 0.0);
  EXPECT_TRUE(out.wheels[0].estimate_valid);  // still estimating while turning
}

TEST(TractionCore, StaleTelemetryGivesScaleOneAndWarning)
{
  const auto c = makeConfig(true);
  const double s_high = rosey_traction::sMax(wheelLoad(c)) + 0.1;
  TractionCore core(c);
  auto in = makeInput(1.0, currentForSlip(c, s_high));
  in.joints_fresh = false;
  const auto out = core.step(in);
  EXPECT_DOUBLE_EQ(out.scale, 1.0);
  EXPECT_TRUE(hasWarning(out, "stale"));
  for (const auto & w : out.wheels) {EXPECT_FALSE(w.estimate_valid);}
}

TEST(TractionCore, MissingJointGivesWarning)
{
  TractionCore core(makeConfig());
  auto in = makeInput(1.0, 2.0);
  in.wheels[3].present = false;
  const auto out = core.step(in);
  EXPECT_TRUE(hasWarning(out, "back_right_wheel_joint"));
  for (const auto & w : out.wheels) {EXPECT_FALSE(w.estimate_valid);}
  EXPECT_DOUBLE_EQ(out.scale, 1.0);
}

TEST(TractionCore, FrozenTelemetryWhileMoving)
{
  const auto c = makeConfig();
  TractionCore core(c);
  const auto in = makeInput(1.0, currentForSlip(c, 0.1));
  CycleOutput out;
  // First message sets the reference; each identical message after it counts once.
  for (int i = 0; i <= c.frozen_cycles - 1; ++i) {
    out = core.step(in);
    EXPECT_FALSE(hasWarning(out, "frozen")) << "message " << i;
  }
  out = core.step(in);
  EXPECT_TRUE(hasWarning(out, "frozen"));
  EXPECT_FALSE(out.wheels[0].estimate_valid);
  EXPECT_DOUBLE_EQ(out.scale, 1.0);

  // A changed value clears it.
  auto changed = in;
  changed.wheels[2].current += 1e-6;
  out = core.step(changed);
  EXPECT_FALSE(hasWarning(out, "frozen"));
  EXPECT_TRUE(out.wheels[0].estimate_valid);
}

TEST(TractionCore, FrozenIgnoresStoppedWheelsAndRepeatedTicks)
{
  const auto c = makeConfig();
  TractionCore core(c);
  // Stopped: identical zeros are normal.
  for (int i = 0; i < 3 * c.frozen_cycles; ++i) {
    EXPECT_FALSE(hasWarning(core.step(makeInput(0.0, 0.0)), "frozen"));
  }
  // Moving, but the timer ticked without a new message: does not count.
  auto in = makeInput(1.0, 2.0);
  core.step(in);
  in.joints_new = false;
  for (int i = 0; i < 3 * c.frozen_cycles; ++i) {
    EXPECT_FALSE(hasWarning(core.step(in), "frozen"));
  }
}

TEST(TractionCore, ReversingGivesNoEstimate)
{
  const auto c = makeConfig();
  TractionCore core(c);
  const auto out = core.step(makeInput(-1.0, currentForSlip(c, 0.1)));
  for (const auto & w : out.wheels) {
    EXPECT_FALSE(w.estimate_valid);
    EXPECT_LT(w.torque, 0.0);
  }
  EXPECT_TRUE(hasWarning(out, "reversing"));
  EXPECT_DOUBLE_EQ(out.scale, 1.0);
}

TEST(TractionCore, ImuTiltScalesLoadAndStaleImuUsesFlat)
{
  const auto c = makeConfig();
  TractionCore core(c);
  auto in = makeInput(0.0, 0.0);
  in.tilt_cos = std::cos(0.2);
  in.pitch = 0.2;
  auto out = core.step(in);
  EXPECT_NEAR(out.wheels[0].load, wheelLoad(c) * std::cos(0.2), 1e-9);
  EXPECT_DOUBLE_EQ(out.pitch, 0.2);

  in.imu_fresh = false;
  out = core.step(in);
  EXPECT_NEAR(out.wheels[0].load, wheelLoad(c), 1e-9);
  EXPECT_DOUBLE_EQ(out.pitch, 0.0);
  EXPECT_TRUE(hasWarning(out, "imu stale"));
}

TEST(TractionCore, FrozenWhenCommandedButTelemetryStuck)
{
  // Telemetry stuck at zero while the rover is told to drive counts as frozen.
  const auto c = makeConfig();
  TractionCore core(c);
  auto in = makeInput(0.0, 0.0);
  in.cmd_linear_x = 0.2;
  CycleOutput out;
  for (int i = 0; i < c.frozen_cycles; ++i) {
    out = core.step(in);
    EXPECT_FALSE(hasWarning(out, "frozen")) << "message " << i;
  }
  out = core.step(in);
  EXPECT_TRUE(hasWarning(out, "frozen"));

  // Below moving_cmd_min it is just a stopped rover.
  TractionCore core2(c);
  in.cmd_linear_x = 0.5 * c.moving_cmd_min;
  for (int i = 0; i < 3 * c.frozen_cycles; ++i) {
    EXPECT_FALSE(hasWarning(core2.step(in), "frozen"));
  }
}

TEST(TractionCore, TorqueTermBacksUpInvalidEstimate)
{
  // Torque well above T(W, 0.9): the estimator gives up, the torque term still limits.
  const auto c = makeConfig(true);
  const auto t_09 = rosey_traction::torqueAt(wheelLoad(c), 0.9, c.model);
  ASSERT_TRUE(t_09.has_value());
  const double current = 1.3 * *t_09 / c.wheels[0].kt + c.wheels[0].i0;
  TractionCore core(c);
  const auto out = core.step(makeInput(1.0, current));
  for (const auto & w : out.wheels) {
    EXPECT_FALSE(w.estimate_valid);
    EXPECT_TRUE(w.limiting);
  }
  EXPECT_GT(out.error, 0.0);
  EXPECT_LT(out.scale, 1.0);
}

TEST(TractionCore, TorqueAndSlipTermsAgreeInSign)
{
  // The basis for "the torque term mainly backs up an invalid estimate": T rises with s, so
  // T > t_max exactly when s > s_max, for the loads the rover sees (flat to 30 deg tilt).
  const auto c = makeConfig();
  for (double tilt_cos : {1.0, std::cos(15.0 * rosey_traction::kDegToRad),
      std::cos(30.0 * rosey_traction::kDegToRad)})
  {
    const double w = wheelLoad(c) * tilt_cos;
    const double s_max = rosey_traction::sMax(w);
    const auto t_max = rosey_traction::torqueAt(w, s_max, c.model);
    ASSERT_TRUE(t_max.has_value());
    double t_prev = -1.0;
    for (double s = 0.02; s <= 0.9; s += 0.02) {
      const auto t = rosey_traction::torqueAt(w, s, c.model);
      ASSERT_TRUE(t.has_value());
      EXPECT_GT(*t, t_prev) << "W=" << w << " s=" << s;
      if (std::abs(s - s_max) > 1e-3) {
        EXPECT_EQ(*t > *t_max, s > s_max) << "W=" << w << " s=" << s;
      }
      t_prev = *t;
    }
  }
}

TEST(TractionCore, EffortSourceWithoutOffset)
{
  // Effort is used as torque directly: |effort| with the sign from omega. Current is 0 here, so
  // the current path alone would give no estimate.
  auto c = makeConfig();
  c.torque_source = TorqueSource::kEffort;
  const double s_true = 0.5 * rosey_traction::sMax(wheelLoad(c));
  const auto t = rosey_traction::torqueAt(wheelLoad(c), s_true, c.model);
  ASSERT_TRUE(t.has_value());
  auto in = makeInput(1.0, 0.0);
  for (auto & w : in.wheels) {
    w.has_effort = true;
    w.effort = *t;
  }
  in.wheels[1].effort = -*t;  // the hardware has no sign; only the magnitude is used
  TractionCore core(c);
  const auto out = core.step(in);
  for (size_t i = 0; i < out.wheels.size(); ++i) {
    const auto & w = out.wheels[i];
    ASSERT_TRUE(w.estimate_valid) << w.joint_name;
    EXPECT_NEAR(w.torque, *t, 1e-12);
    EXPECT_NEAR(w.slip_est, s_true, 0.005);
    EXPECT_DOUBLE_EQ(w.effort_reported, in.wheels[i].effort);
  }
  EXPECT_EQ(out.status(), "ok");
}

TEST(TractionCore, EffortOffsetRemovesNoLoadPart)
{
  // The hardware effort includes the no-load torque (no I0 offset). Without an offset the slip
  // reads high; with the matching offset it is recovered.
  auto c = makeConfig();
  c.torque_source = TorqueSource::kEffort;
  const double s_true = 0.5 * rosey_traction::sMax(wheelLoad(c));
  const auto t = rosey_traction::torqueAt(wheelLoad(c), s_true, c.model);
  ASSERT_TRUE(t.has_value());
  const double no_load = 0.45;
  auto in = makeInput(1.0, 0.0);
  for (auto & w : in.wheels) {
    w.has_effort = true;
    w.effort = *t + no_load;
  }

  TractionCore biased(c);
  const auto out_biased = biased.step(in);
  ASSERT_TRUE(out_biased.wheels[0].estimate_valid);
  EXPECT_GT(out_biased.wheels[0].slip_est, s_true + 0.02);

  c.effort_offset_nm = no_load;
  TractionCore corrected(c);
  const auto out = corrected.step(in);
  for (const auto & w : out.wheels) {
    ASSERT_TRUE(w.estimate_valid) << w.joint_name;
    EXPECT_NEAR(w.torque, *t, 1e-12);
    EXPECT_NEAR(w.slip_est, s_true, 0.005);
    EXPECT_DOUBLE_EQ(w.effort_reported, *t + no_load);
  }

  // Effort at or below the offset (mock hardware reports 0): no torque, no estimate, no warning.
  for (auto & w : in.wheels) {w.effort = 0.3;}
  const auto idle = corrected.step(in);
  for (const auto & w : idle.wheels) {EXPECT_FALSE(w.estimate_valid);}
  EXPECT_FALSE(hasWarning(idle, "missing"));

  c.effort_offset_nm = -0.1;
  EXPECT_NE(c.validate(), "");
}

TEST(TractionCore, MissingEffortDoesNotBreakCurrentPath)
{
  // Default source is current. A missing or garbage effort interface changes nothing except
  // effort_reported.
  const auto c = makeConfig();
  ASSERT_EQ(c.torque_source, TorqueSource::kCurrent);
  const double s_true = 0.5 * rosey_traction::sMax(wheelLoad(c));
  auto in = makeInput(1.0, currentForSlip(c, s_true));
  in.wheels[2].has_effort = true;
  in.wheels[2].effort = std::nan("");
  in.wheels[3].has_effort = true;
  in.wheels[3].effort = 9.0;
  TractionCore core(c);
  const auto out = core.step(in);
  for (const auto & w : out.wheels) {
    ASSERT_TRUE(w.estimate_valid) << w.joint_name;
    EXPECT_NEAR(w.slip_est, s_true, 0.005);
  }
  EXPECT_TRUE(std::isnan(out.wheels[0].effort_reported));
  EXPECT_TRUE(std::isnan(out.wheels[2].effort_reported));
  EXPECT_DOUBLE_EQ(out.wheels[3].effort_reported, 9.0);
  EXPECT_EQ(out.status(), "ok");
}

TEST(TractionCore, EffortSourceMissingEffortGivesWarning)
{
  auto c = makeConfig(true);
  c.torque_source = TorqueSource::kEffort;
  auto in = makeInput(1.0, 2.0);
  for (auto & w : in.wheels) {
    w.has_effort = true;
    w.effort = 3.6;
  }
  in.wheels[2].has_effort = false;
  TractionCore core(c);
  const auto out = core.step(in);
  EXPECT_TRUE(hasWarning(out, "back_left_wheel_joint missing effort"));
  for (const auto & w : out.wheels) {EXPECT_FALSE(w.estimate_valid);}
  EXPECT_DOUBLE_EQ(out.scale, 1.0);
}

TEST(TractionCore, SteadySpeedWithAdvancingPositionIsNotFrozen)
{
  // At a steady speed the quantized velocity and current can repeat for many messages. The
  // position keeps advancing, so this is live telemetry, not frozen.
  const auto c = makeConfig();
  TractionCore core(c);
  auto in = makeInput(1.0, currentForSlip(c, 0.1));
  for (int i = 0; i < 3 * c.frozen_cycles; ++i) {
    for (auto & w : in.wheels) {
      w.has_position = true;
      w.position = 0.1 * i;
    }
    const auto out = core.step(in);
    EXPECT_FALSE(hasWarning(out, "frozen")) << "message " << i;
    EXPECT_TRUE(out.wheels[0].estimate_valid) << "message " << i;
  }
}

TEST(TractionCore, PositionStuckWhileWheelTurnsIsFrozen)
{
  // One wheel reports omega = 1 rad/s but its position stops changing: frozen, even though the
  // other values keep changing.
  const auto c = makeConfig(true);
  TractionCore core(c);
  auto in = makeInput(1.0, currentForSlip(c, 0.1));
  for (auto & w : in.wheels) {w.has_position = true;}
  CycleOutput out;
  for (int i = 0; i <= c.frozen_cycles; ++i) {
    for (size_t j = 0; j < in.wheels.size(); ++j) {
      in.wheels[j].current += 1e-3;                       // live-looking jitter
      if (j != 1) {in.wheels[j].position = 0.1 * i;}      // front_right stuck at 0
    }
    out = core.step(in);
    // The first message only sets the reference, so `frozen_cycles` stuck messages follow it.
    if (i < c.frozen_cycles) {EXPECT_FALSE(hasWarning(out, "frozen")) << "message " << i;}
  }
  EXPECT_TRUE(hasWarning(out, "frozen"));
  EXPECT_DOUBLE_EQ(out.scale, 1.0);

  // Every wheel's position moves again: cleared.
  for (auto & w : in.wheels) {w.position += 1.0;}
  out = core.step(in);
  EXPECT_FALSE(hasWarning(out, "frozen"));
}

TEST(TractionCore, StalledWheelIsNotFrozen)
{
  // A wheel that is physically stalled reports omega near 0 and a constant position; with the
  // current changing that is real telemetry, not a frozen read.
  const auto c = makeConfig();
  TractionCore core(c);
  auto in = makeInput(0.0, 2.0);
  in.cmd_linear_x = 0.2;
  for (auto & w : in.wheels) {w.has_position = true;}
  for (int i = 0; i < 3 * c.frozen_cycles; ++i) {
    for (auto & w : in.wheels) {w.current += 1e-3;}
    EXPECT_FALSE(hasWarning(core.step(in), "frozen")) << "message " << i;
  }
}

// Phase 5c Step 11: per-wheel load from the COM, load transfer, run-time slip limits.

namespace
{

// FitRosey vehicle (traction.yaml vehicles.fitrosey_urdf); the load arithmetic does not depend on
// which rover the numbers come from.
CoreConfig urdfConfig(bool load_transfer)
{
  CoreConfig c = makeConfig();
  c.mass_kg = 14.676;
  c.wheelbase_m = 0.3762;
  c.com_x_from_rear_axle_m = 0.2279;
  c.com_height_m = 0.2716;
  c.model.r = 0.150;
  c.load_transfer = load_transfer;
  return c;
}

double deg(double d) {return d * rosey_traction::kDegToRad;}

}  // namespace

TEST(TractionCore, RuntimeLimitsEqualCompiledTableForOctaveParams)
{
  const TractionCore core(makeConfig());
  const auto & a = core.limits();
  const auto & b = rosey_traction::SlipLimits::compiled();
  ASSERT_EQ(a.loadCount(), b.loadCount());
  ASSERT_EQ(a.alphaCount(), b.alphaCount());
  for (int i = 0; i < a.loadCount(); ++i) {
    EXPECT_EQ(a.load(i), b.load(i));
    EXPECT_EQ(a.sMaxAt(i), b.sMaxAt(i));
    for (int j = 0; j < a.alphaCount(); ++j) {EXPECT_EQ(a.sMinAt(i, j), b.sMinAt(i, j));}
  }
}

TEST(TractionCore, StaticSplitFromCom)
{
  const CoreConfig c = urdfConfig(false);
  ASSERT_TRUE(c.validate().empty()) << c.validate();
  const auto w = rosey_traction::wheelLoads(c, 1.0, 0.0);
  const double mg = c.mass_kg * c.gravity;
  ASSERT_EQ(w.size(), 4u);
  EXPECT_NEAR((w[0] + w[1]) / mg, 0.606, 5e-4);
  EXPECT_NEAR((w[2] + w[3]) / mg, 0.394, 5e-4);
  EXPECT_NEAR(w[0], 43.6, 0.05);
  EXPECT_NEAR(w[2], 28.4, 0.05);
  EXPECT_DOUBLE_EQ(w[0], w[1]);
  EXPECT_DOUBLE_EQ(w[2], w[3]);
  // Without load_transfer the pitch is ignored; only the tilt cosine scales the loads.
  const auto t = rosey_traction::wheelLoads(c, std::cos(deg(15)), -deg(15));
  EXPECT_NEAR(t[0], w[0] * std::cos(deg(15)), 1e-9);
  EXPECT_NEAR(t[2], w[2] * std::cos(deg(15)), 1e-9);
}

TEST(TractionCore, LoadTransferOnSlopes)
{
  const CoreConfig c = urdfConfig(true);
  const double mg = c.mass_kg * c.gravity;
  const auto flat = rosey_traction::wheelLoads(c, 1.0, 0.0);
  for (double a : {-20.0, -10.0, 0.0, 10.0, 20.0, 30.0}) {
    SCOPED_TRACE("alpha " + std::to_string(a));
    // Nose-up alpha is pitch = -alpha (REP-103).
    const auto w = rosey_traction::wheelLoads(c, std::cos(deg(a)), -deg(a));
    EXPECT_NEAR(w[0] + w[1] + w[2] + w[3], mg * std::cos(deg(a)), 1e-9);
    if (a > 0.0) {   // uphill: load moves to the rear
      EXPECT_LT(w[0], flat[0] * std::cos(deg(a)));
      EXPECT_GT(w[2], flat[2] * std::cos(deg(a)));
    }
    if (a < 0.0) {   // downhill: to the front
      EXPECT_GT(w[0], flat[0] * std::cos(deg(a)));
      EXPECT_LT(w[2], flat[2] * std::cos(deg(a)));
    }
  }
  // Static tip-over: front axle load reaches 0 at atan(a_r / h) = 40.0 deg uphill.
  const auto before = rosey_traction::wheelLoads(c, std::cos(deg(39.5)), -deg(39.5));
  const auto after = rosey_traction::wheelLoads(c, std::cos(deg(40.5)), -deg(40.5));
  EXPECT_GT(before[0], 0.0);
  EXPECT_LT(before[0], 1.0);   // of 43.6 N on the flat
  EXPECT_EQ(after[0], 0.0);
  EXPECT_NEAR(after[2] + after[3], mg * std::cos(deg(40.5)), 1e-9);
}

TEST(TractionCore, StepUsesPerWheelLoadAndLimits)
{
  const CoreConfig c = urdfConfig(true);
  TractionCore core(c);
  CycleInput in = makeInput(3.0, currentForSlip(urdfConfig(false), 0.1));
  in.cmd_linear_x = 0.3;
  in.tilt_cos = std::cos(deg(10));
  in.pitch = -deg(10);   // 10 deg uphill
  const auto out = core.step(in);
  const auto w = rosey_traction::wheelLoads(c, in.tilt_cos, in.pitch);
  ASSERT_EQ(out.wheels.size(), 4u);
  for (size_t i = 0; i < 4; ++i) {
    EXPECT_DOUBLE_EQ(out.wheels[i].load, w[i]);
    EXPECT_DOUBLE_EQ(out.wheels[i].s_max, core.limits().sMax(w[i]));
  }
  EXPECT_LT(out.wheels[0].load, out.wheels[2].load);
}

TEST(TractionCore, ValidateNeedsBothAxles)
{
  CoreConfig c = makeConfig();
  for (auto & w : c.wheels) {w.front = true;}
  EXPECT_FALSE(c.validate().empty());
  c = makeConfig();
  c.com_x_from_rear_axle_m = c.wheelbase_m;
  EXPECT_FALSE(c.validate().empty());
}

// Phase 5b Step 9: dig-in guard.

namespace
{

CycleInput forwardInput(double current, double cmd_x = 0.2)
{
  CycleInput in = makeInput(3.0, current);
  in.cmd_linear_x = cmd_x;
  return in;
}

// Steps the core n times with changing positions (so the frozen guard stays quiet).
CycleOutput runCycles(TractionCore & core, CycleInput in, int n, double & pos)
{
  CycleOutput out;
  for (int k = 0; k < n; ++k) {
    pos += 0.3;
    for (auto & w : in.wheels) {
      w.has_position = true;
      w.position = pos;
    }
    out = core.step(in);
  }
  return out;
}

}  // namespace

TEST(TractionCore, DigInFlagOnlyByCurrent)
{
  CoreConfig c = makeConfig(true);   // enabled, but dig_in_stop is false by default
  TractionCore core(c);
  double pos = 0.0;
  auto out = runCycles(core, forwardInput(5.0), 19, pos);   // 1.9 s above 4 A
  EXPECT_FALSE(out.dig_in);
  out = runCycles(core, forwardInput(5.0), 1, pos);         // 2.0 s
  EXPECT_TRUE(out.dig_in);
  EXPECT_FALSE(out.stop);
  EXPECT_TRUE(hasWarning(out, "dig-in"));
  out = runCycles(core, forwardInput(currentForSlip(c, 0.1)), 1, pos);   // condition gone
  EXPECT_FALSE(out.dig_in);
  EXPECT_FALSE(hasWarning(out, "dig-in"));
}

TEST(TractionCore, DigInBySlip)
{
  CoreConfig c = makeConfig();
  ASSERT_DOUBLE_EQ(c.dig_in_slip, 0.8);
  // Slip 0.7 is past S_MAX for both soil sets but below dig_in_slip: limited, not a dig-in.
  {
    TractionCore core(c);
    double pos = 0.0;
    auto out = runCycles(core, forwardInput(currentForSlip(c, 0.7)), 30, pos);
    ASSERT_TRUE(out.wheels[0].estimate_valid);
    EXPECT_GT(out.wheels[0].slip_est, 0.65);
    EXPECT_FALSE(out.dig_in);
  }
  TractionCore core(c);
  double pos = 0.0;
  const double i_slip = currentForSlip(c, 0.85);
  ASSERT_LT(i_slip, c.dig_in_current_a);   // only the slip criterion can fire
  auto out = runCycles(core, forwardInput(i_slip), 20, pos);
  ASSERT_TRUE(out.wheels[0].estimate_valid);
  EXPECT_GT(out.wheels[0].slip_est, c.dig_in_slip);
  EXPECT_TRUE(out.dig_in);
  // A break in the condition restarts the timer.
  core.reset();
  pos = 0.0;
  runCycles(core, forwardInput(i_slip), 15, pos);
  runCycles(core, forwardInput(currentForSlip(c, 0.1)), 1, pos);
  out = runCycles(core, forwardInput(i_slip), 15, pos);
  EXPECT_FALSE(out.dig_in);
}

TEST(TractionCore, DigInStopLatchesAndReleases)
{
  CoreConfig c = makeConfig(true);
  c.dig_in_stop = true;
  TractionCore core(c);
  double pos = 0.0;
  auto out = runCycles(core, forwardInput(5.0), 20, pos);
  EXPECT_TRUE(out.dig_in);
  EXPECT_TRUE(out.stop);
  // Current back to normal, command still forward: stays latched.
  out = runCycles(core, forwardInput(currentForSlip(c, 0.1)), 10, pos);
  EXPECT_TRUE(out.stop);
  EXPECT_TRUE(out.dig_in);
  EXPECT_TRUE(hasWarning(out, "stopped until linear.x returns to zero"));
  // Command returns to zero: released.
  out = runCycles(core, forwardInput(currentForSlip(c, 0.1), 0.0), 1, pos);
  EXPECT_FALSE(out.stop);
  EXPECT_FALSE(out.dig_in);
  out = runCycles(core, forwardInput(currentForSlip(c, 0.1)), 5, pos);
  EXPECT_FALSE(out.stop);
}

TEST(TractionCore, DigInMonitorModeNeverStops)
{
  CoreConfig c = makeConfig(false);
  c.dig_in_stop = true;
  TractionCore core(c);
  double pos = 0.0;
  const auto out = runCycles(core, forwardInput(5.0), 25, pos);
  EXPECT_TRUE(out.dig_in);
  EXPECT_FALSE(out.stop);
}

TEST(TractionCore, DigInNotWhileStoppedOrReversing)
{
  CoreConfig c = makeConfig(true);
  c.dig_in_stop = true;
  TractionCore core(c);
  double pos = 0.0;
  // High current with a zero command (e.g. holding on a slope), with no command, and reversing.
  auto out = runCycles(core, forwardInput(5.0, 0.0), 30, pos);
  EXPECT_FALSE(out.dig_in);
  CycleInput none = forwardInput(5.0);
  none.have_command = false;
  out = runCycles(core, none, 30, pos);
  EXPECT_FALSE(out.dig_in);
  out = runCycles(core, forwardInput(5.0, -0.2), 30, pos);
  EXPECT_FALSE(out.dig_in);
  EXPECT_FALSE(out.stop);
}

// Current plausibility guard.

namespace
{

CycleInput withCurrent(CycleInput in, size_t wheel, double current)
{
  in.wheels[wheel].current = current;
  return in;
}

}  // namespace

TEST(TractionCore, CurrentGuardHoldsASingleSpike)
{
  // The 2026 teleop glitch: one 104.62 A sample on a straight. Without the guard it drives k to
  // k_min; with it the wheel's last good current is used and nothing happens.
  for (const bool guard : {true, false}) {
    CoreConfig c = makeConfig(true);
    if (!guard) {c.current_max_a = 1e9;}
    TractionCore core(c);
    double pos = 0.0;
    const double i_ok = currentForSlip(c, 0.1);
    auto out = runCycles(core, forwardInput(i_ok), 10, pos);
    ASSERT_DOUBLE_EQ(out.scale, 1.0);
    const double t_before = out.wheels[3].torque;
    out = runCycles(core, withCurrent(forwardInput(i_ok), 3, 104.62), 1, pos);
    if (guard) {
      EXPECT_DOUBLE_EQ(out.scale, 1.0);
      EXPECT_DOUBLE_EQ(out.wheels[3].torque, t_before);
      EXPECT_DOUBLE_EQ(out.wheels[3].current, 104.62);   // reported as received
      EXPECT_TRUE(out.wheels[3].estimate_valid);
      EXPECT_TRUE(hasWarning(out, "back_right_wheel_joint current implausible, holding"));
    } else {
      EXPECT_LT(out.scale, 0.95);
    }
    out = runCycles(core, forwardInput(i_ok), 1, pos);
    EXPECT_FALSE(hasWarning(out, "implausible"));
  }
}

TEST(TractionCore, CurrentGuardIgnoresAWheelAfterTheHoldTime)
{
  CoreConfig c = makeConfig(true);
  ASSERT_DOUBLE_EQ(c.current_hold_s, 0.5);
  TractionCore core(c);
  double pos = 0.0;
  const double i_ok = currentForSlip(c, 0.1);
  runCycles(core, forwardInput(i_ok), 10, pos);
  // Held from the first bad cycle (0 s) through 0.5 s: 6 cycles at 10 Hz.
  CycleOutput out;
  for (int k = 0; k < 6; ++k) {
    out = runCycles(core, withCurrent(forwardInput(i_ok), 0, 60.0), 1, pos);
    EXPECT_TRUE(hasWarning(out, "front_left_wheel_joint current implausible, holding")) << k;
    EXPECT_TRUE(out.wheels[0].estimate_valid) << k;
  }
  out = runCycles(core, withCurrent(forwardInput(i_ok), 0, 60.0), 1, pos);
  EXPECT_TRUE(hasWarning(out, "front_left_wheel_joint current implausible, wheel ignored"));
  EXPECT_FALSE(out.wheels[0].estimate_valid);
  EXPECT_FALSE(out.wheels[0].limiting);
  EXPECT_TRUE(std::isnan(out.wheels[0].torque));
  EXPECT_TRUE(out.wheels[1].estimate_valid);   // the other wheels carry on
  EXPECT_DOUBLE_EQ(out.scale, 1.0);
  // One plausible sample brings the wheel back.
  out = runCycles(core, forwardInput(i_ok), 1, pos);
  EXPECT_TRUE(out.wheels[0].estimate_valid);
  EXPECT_FALSE(hasWarning(out, "implausible"));
}

TEST(TractionCore, CurrentGuardNanAndNoGoodSampleYet)
{
  CoreConfig c = makeConfig(true);
  TractionCore core(c);
  double pos = 0.0;
  const double i_ok = currentForSlip(c, 0.1);
  // Implausible from the very first sample: nothing to hold, so the wheel is left out.
  auto out = runCycles(core, withCurrent(forwardInput(i_ok), 2, -40.0), 1, pos);
  EXPECT_TRUE(hasWarning(out, "back_left_wheel_joint current implausible, wheel ignored"));
  EXPECT_FALSE(out.wheels[2].estimate_valid);
  runCycles(core, forwardInput(i_ok), 3, pos);
  // NaN counts as implausible.
  out = runCycles(core, withCurrent(forwardInput(i_ok), 2, std::nan("")), 1, pos);
  EXPECT_TRUE(hasWarning(out, "back_left_wheel_joint current implausible, holding"));
  EXPECT_TRUE(out.wheels[2].estimate_valid);
}

TEST(TractionCore, CurrentGuardAndDigIn)
{
  CoreConfig c = makeConfig(true);
  TractionCore core(c);
  double pos = 0.0;
  const double i_ok = currentForSlip(c, 0.1);
  ASSERT_LT(i_ok, c.dig_in_current_a);
  runCycles(core, forwardInput(i_ok), 5, pos);
  // Glitches every other cycle for 3 s: each is held, none counts toward dig-in.
  CycleOutput out;
  for (int k = 0; k < 30; ++k) {
    out = runCycles(core, (k % 2 == 0) ? withCurrent(forwardInput(i_ok), 1, 80.0) :
        forwardInput(i_ok), 1, pos);
    EXPECT_FALSE(out.dig_in) << k;
  }
  // A current stuck above the limit past the hold time does count (the conservative side).
  out = runCycles(core, withCurrent(forwardInput(i_ok), 1, 80.0), 28, pos);
  EXPECT_TRUE(hasWarning(out, "front_right_wheel_joint current implausible, wheel ignored"));
  EXPECT_TRUE(out.dig_in);
}

TEST(TractionCore, CurrentGuardConfigValidates)
{
  auto c = makeConfig();
  c.current_max_a = 0.0;
  EXPECT_FALSE(c.validate().empty());
  c = makeConfig();
  c.current_hold_s = -0.1;
  EXPECT_FALSE(c.validate().empty());
  c = makeConfig();
  c.current_max_a = c.dig_in_current_a;   // dig-in by current could never fire
  EXPECT_FALSE(c.validate().empty());
  c = makeConfig();
  c.current_hold_s = 0.0;                 // no hold: a glitch drops the wheel for that cycle
  EXPECT_EQ(c.validate(), "");
}
