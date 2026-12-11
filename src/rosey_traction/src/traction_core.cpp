#include "rosey_traction/traction_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>

#include "rosey_traction/current_to_torque.hpp"
#include "rosey_traction/slip_table_gen.hpp"
#include "rosey_traction/slip_table_lookup.hpp"

namespace rosey_traction
{

namespace
{
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

SlipLimits makeLimits(const CoreConfig & c)
{
  SlipTableSpec spec;
  spec.mass_kg = c.mass_kg;
  spec.gravity = c.gravity;
  return SlipLimits(generateSlipTable(c.model, spec));
}
}  // namespace

std::vector<double> wheelLoads(const CoreConfig & c, double tilt_cos, double pitch)
{
  const double mg = c.mass_kg * c.gravity;
  const double L = c.wheelbase_m;
  const double a_r = c.com_x_from_rear_axle_m;
  const double a_f = L - a_r;
  const double sin_up = c.load_transfer ? std::sin(-pitch) : 0.0;
  const double total = mg * tilt_cos;
  const double front = std::clamp(mg * (a_r * tilt_cos - c.com_height_m * sin_up) / L, 0.0, total);
  const double rear = std::clamp(mg * (a_f * tilt_cos + c.com_height_m * sin_up) / L, 0.0, total);
  int n_front = 0;
  for (const auto & w : c.wheels) {n_front += w.front ? 1 : 0;}
  const int n_rear = static_cast<int>(c.wheels.size()) - n_front;
  std::vector<double> loads;
  for (const auto & w : c.wheels) {
    loads.push_back(w.front ? front / n_front : rear / n_rear);
  }
  return loads;
}

std::string CoreConfig::validate() const
{
  if (wheels.empty()) {return "no wheels configured";}
  for (const auto & w : wheels) {
    if (w.joint_name.empty()) {return "empty joint name";}
    if (!(w.kt > 0.0)) {return "kt must be > 0 for " + w.joint_name;}
    if (!(w.i0 >= 0.0)) {return "i0 must be >= 0 for " + w.joint_name;}
  }
  int n_front = 0;
  for (const auto & w : wheels) {n_front += w.front ? 1 : 0;}
  if (n_front == 0 || n_front == static_cast<int>(wheels.size())) {
    return "need at least one front and one rear wheel";
  }
  if (!(mass_kg > 0.0)) {return "mass_kg must be > 0";}
  if (!(wheelbase_m > 0.0)) {return "wheelbase_m must be > 0";}
  if (!(com_x_from_rear_axle_m > 0.0 && com_x_from_rear_axle_m < wheelbase_m)) {
    return "com_x_from_rear_axle_m must be between 0 and wheelbase_m";
  }
  if (!(com_height_m >= 0.0)) {return "com_height_m must be >= 0";}
  if (!(dig_in_slip > 0.0 && dig_in_slip <= 1.0)) {return "dig_in_slip must be in (0, 1]";}
  if (!(dig_in_current_a > 0.0)) {return "dig_in_current_a must be > 0";}
  if (!(dig_in_time_s > 0.0)) {return "dig_in_time_s must be > 0";}
  if (!(current_max_a > 0.0)) {return "current_max_a must be > 0";}
  if (!(current_hold_s >= 0.0)) {return "current_hold_s must be >= 0";}
  if (!(dig_in_current_a < current_max_a)) {
    return "dig_in_current_a must be below current_max_a";
  }
  if (!(gravity > 0.0)) {return "gravity must be > 0";}
  if (!(omega_min >= 0.0)) {return "omega_min must be >= 0";}
  if (!(turn_bypass_threshold >= 0.0)) {return "turn_bypass_threshold must be >= 0";}
  if (!(moving_cmd_min >= 0.0)) {return "moving_cmd_min must be >= 0";}
  if (frozen_cycles < 1) {return "frozen_cycles must be >= 1";}
  if (!(effort_offset_nm >= 0.0)) {return "effort_offset_nm must be >= 0";}
  if (!(limiter.kp >= 0.0)) {return "kp must be >= 0";}
  if (!(limiter.ki > 0.0)) {return "ki must be > 0";}
  if (!(limiter.ki_bleed >= 0.0)) {return "ki_bleed must be >= 0";}
  if (!(limiter.k_min > 0.0 && limiter.k_min <= 1.0)) {return "k_min must be in (0, 1]";}
  return model.validate();
}

std::string CycleOutput::status() const
{
  if (warnings.empty()) {return "ok";}
  std::ostringstream os;
  for (size_t i = 0; i < warnings.size(); ++i) {
    if (i > 0) {os << "; ";}
    os << warnings[i];
  }
  return os.str();
}

TractionCore::TractionCore(const CoreConfig & config)
: config_(config),
  estimator_(config.model),
  limits_(makeLimits(config)),
  limiter_(config.limiter),
  warm_(config.wheels.size()),
  last_inputs_(config.wheels.size()),
  last_good_(config.wheels.size()),
  bad_time_(config.wheels.size())
{
}

void TractionCore::reset()
{
  limiter_.reset();
  std::fill(warm_.begin(), warm_.end(), std::nullopt);
  std::fill(last_inputs_.begin(), last_inputs_.end(), WheelInput());
  std::fill(last_good_.begin(), last_good_.end(), std::nullopt);
  std::fill(bad_time_.begin(), bad_time_.end(), std::nullopt);
  frozen_count_ = 0;
  dig_in_time_ = 0.0;
  dig_in_latched_ = false;
}

void TractionCore::setEnabled(bool enabled)
{
  config_.limiter.enabled = enabled;
  limiter_.setEnabled(enabled);
}

bool TractionCore::updateFrozen(const CycleInput & in)
{
  if (!in.joints_new) {
    return frozen_count_ >= config_.frozen_cycles;
  }
  // Moving: a wheel turns, or a forward/backward command is active. The second case catches
  // telemetry that froze at zero while the rover was told to drive.
  bool moving = in.have_command && std::abs(in.cmd_linear_x) > config_.moving_cmd_min;
  bool identical = true;
  bool position_stuck = false;
  // Exact comparison on purpose: live telemetry always jitters in the last digits.
  // NaN compares equal to NaN here, so a stuck NaN also counts as frozen.
  const auto same = [](double a, double b) {
      return a == b || (std::isnan(a) && std::isnan(b));
    };
  for (size_t i = 0; i < in.wheels.size(); ++i) {
    const auto & now = in.wheels[i];
    const auto & last = last_inputs_[i];
    const bool turning = std::abs(now.omega) >= config_.omega_min;
    if (turning) {moving = true;}
    const bool position_known = now.has_position && last.has_position;
    const bool position_same = position_known && same(now.position, last.position);
    if (position_same && turning) {position_stuck = true;}
    if (now.present != last.present || !same(now.omega, last.omega) ||
      !same(now.current, last.current) || (position_known && !position_same) ||
      now.has_position != last.has_position)
    {
      identical = false;
    }
  }
  last_inputs_ = in.wheels;
  frozen_count_ = (position_stuck || (moving && identical)) ? frozen_count_ + 1 : 0;
  return frozen_count_ >= config_.frozen_cycles;
}

CycleOutput TractionCore::step(const CycleInput & in)
{
  CycleOutput out;
  const size_t n = config_.wheels.size();
  out.wheels.resize(n);

  // Telemetry checks.
  const bool use_effort = config_.torque_source == TorqueSource::kEffort;
  bool telemetry_ok = in.joints_fresh && in.wheels.size() == n;
  if (!in.joints_fresh) {
    out.warnings.push_back("joint states stale");
  } else if (in.wheels.size() != n) {
    out.warnings.push_back("internal: wheel input count mismatch");
  } else {
    for (size_t i = 0; i < n; ++i) {
      if (!in.wheels[i].present) {
        telemetry_ok = false;
        out.warnings.push_back(config_.wheels[i].joint_name + " missing velocity or current");
      } else if (use_effort && !in.wheels[i].has_effort) {
        telemetry_ok = false;
        out.warnings.push_back(config_.wheels[i].joint_name + " missing effort");
      }
    }
  }
  bool frozen = false;
  if (telemetry_ok) {
    frozen = updateFrozen(in);
    if (frozen) {
      telemetry_ok = false;
      out.warnings.push_back("joint states frozen");
    }
  }

  // Current plausibility guard (see the header): the current and effort used for torque.
  std::vector<double> cur_used(n, 0.0);
  std::vector<double> eff_used(n, kNaN);
  std::vector<bool> ignored(n, false);
  for (size_t i = 0; i < n && i < in.wheels.size(); ++i) {
    const auto & wi = in.wheels[i];
    cur_used[i] = wi.current;
    eff_used[i] = wi.has_effort ? wi.effort : kNaN;
    if (!telemetry_ok) {
      continue;
    }
    if (std::isfinite(wi.current) && std::abs(wi.current) <= config_.current_max_a) {
      last_good_[i] = GoodSample{wi.current, eff_used[i]};
      bad_time_[i].reset();
      continue;
    }
    bad_time_[i] = bad_time_[i] ? *bad_time_[i] + in.dt : 0.0;
    const auto & name = config_.wheels[i].joint_name;
    if (last_good_[i] && *bad_time_[i] <= config_.current_hold_s + 1e-9) {
      cur_used[i] = last_good_[i]->current;
      eff_used[i] = last_good_[i]->effort;
      out.warnings.push_back(name + " current implausible, holding last good value");
    } else {
      ignored[i] = true;
      out.warnings.push_back(name + " current implausible, wheel ignored");
    }
  }

  // Load.
  double tilt_cos = 1.0;
  if (in.imu_fresh && std::isfinite(in.tilt_cos) && std::isfinite(in.pitch)) {
    tilt_cos = in.tilt_cos;
    out.pitch = in.pitch;
  } else {
    out.warnings.push_back("imu stale, pitch = 0");
  }
  const std::vector<double> loads = wheelLoads(config_, tilt_cos, out.pitch);

  // Per-wheel estimate.
  double error = kNaN;
  bool any_reverse = false;
  for (size_t i = 0; i < n; ++i) {
    const auto & cfg = config_.wheels[i];
    auto & w = out.wheels[i];
    w.joint_name = cfg.joint_name;
    const double load = loads[i];
    w.load = load;
    w.effort_reported = kNaN;
    w.slip_est = kNaN;
    w.theta_f = kNaN;
    w.s_max = limits_.sMax(load);
    const auto t_max = (load > 0.0) ? torqueAt(load, w.s_max, config_.model) : std::nullopt;
    w.t_max = t_max ? *t_max : kNaN;

    if (i < in.wheels.size()) {
      w.omega = in.wheels[i].omega;
      w.current = in.wheels[i].current;
      if (in.wheels[i].has_effort) {w.effort_reported = in.wheels[i].effort;}
      w.torque = ignored[i] ? kNaN : use_effort ?
        effortToTorque(eff_used[i], w.omega, config_.effort_offset_nm) :
        currentToTorque(cur_used[i], w.omega, cfg.kt, cfg.i0);
    }

    // T is 0 unless the source is above its no-load part (|I| > I0, |effort| > offset).
    const bool torque_usable = telemetry_ok && !ignored[i] && load > 0.0 &&
      std::isfinite(w.omega) && std::abs(w.omega) >= config_.omega_min &&
      std::isfinite(w.torque) && w.torque != 0.0;
    if (torque_usable && w.omega < 0.0) {
      any_reverse = true;
    }
    if (!torque_usable || w.omega < 0.0) {
      warm_[i].reset();
      continue;
    }

    // Torque term first: it is available even when the estimator fails, which is its main job
    // (see the header). With a valid estimate it agrees in sign with the slip term.
    double e_i = kNaN;
    if (std::isfinite(w.t_max) && w.t_max > 0.0) {
      e_i = (w.torque - w.t_max) / w.t_max * w.s_max;
    }

    const auto est = estimator_.estimate(load, w.torque, warm_[i]);
    if (est.valid) {
      warm_[i] = WarmStart{est.s, est.theta_f};
      w.estimate_valid = true;
      w.slip_est = est.s;
      w.theta_f = est.theta_f;
      const double e_slip = w.slip_est - w.s_max;
      e_i = std::isnan(e_i) ? e_slip : std::max(e_i, e_slip);
    } else {
      warm_[i].reset();
    }

    if (!std::isnan(e_i)) {
      w.limiting = e_i > 0.0;
      error = std::isnan(error) ? e_i : std::max(error, e_i);
    }
  }
  if (any_reverse) {
    out.warnings.push_back("reversing, no estimate");
  }
  out.error = error;

  // Scale.
  if (!telemetry_ok) {
    limiter_.reset();
    out.scale = 1.0;
  } else if (in.have_command && std::abs(in.cmd_angular_z) > config_.turn_bypass_threshold) {
    limiter_.reset();
    out.scale = 1.0;
    out.bypass_turning = true;
  } else {
    out.scale = limiter_.update(error, in.dt);
  }

  // Dig-in guard.
  const bool forward = in.have_command && in.cmd_linear_x > config_.moving_cmd_min;
  bool digging = false;
  if (forward && telemetry_ok) {
    for (size_t i = 0; i < n; ++i) {
      const auto & w = out.wheels[i];
      // Held value while the guard holds; the raw reading once a wheel is ignored.
      const double i_dig = ignored[i] ? w.current : cur_used[i];
      if (std::abs(i_dig) > config_.dig_in_current_a) {digging = true;}
      if (!out.bypass_turning && w.estimate_valid && w.slip_est > config_.dig_in_slip) {
        digging = true;
      }
    }
  }
  dig_in_time_ = digging ? dig_in_time_ + in.dt : 0.0;
  const bool detected = digging && dig_in_time_ >= config_.dig_in_time_s - 1e-9;
  const bool released = !in.have_command || std::abs(in.cmd_linear_x) <= config_.moving_cmd_min;
  if (!config_.limiter.enabled || !config_.dig_in_stop || released) {
    dig_in_latched_ = false;
  }
  if (detected && config_.dig_in_stop && config_.limiter.enabled && !released) {
    dig_in_latched_ = true;
  }
  out.dig_in = detected || dig_in_latched_;
  out.stop = dig_in_latched_;
  if (out.stop) {
    out.warnings.push_back("dig-in, stopped until linear.x returns to zero");
  } else if (out.dig_in) {
    out.warnings.push_back("dig-in");
  }
  return out;
}

}  // namespace rosey_traction
