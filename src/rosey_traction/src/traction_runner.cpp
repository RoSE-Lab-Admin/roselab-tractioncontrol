#include "rosey_traction/traction_runner.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace rosey_traction
{

namespace
{

double getDouble(const ParamGetter & get, const std::string & name, double def)
{
  return get(name, rclcpp::ParameterValue(def)).get<double>();
}

int64_t getInt(const ParamGetter & get, const std::string & name, int64_t def)
{
  return get(name, rclcpp::ParameterValue(def)).get<int64_t>();
}

bool getBool(const ParamGetter & get, const std::string & name, bool def)
{
  return get(name, rclcpp::ParameterValue(def)).get<bool>();
}

std::string getString(const ParamGetter & get, const std::string & name, const std::string & def)
{
  return get(name, rclcpp::ParameterValue(def)).get<std::string>();
}

std::vector<double> getDoubles(
  const ParamGetter & get, const std::string & name, const std::vector<double> & def)
{
  return get(name, rclcpp::ParameterValue(def)).get<std::vector<double>>();
}

std::vector<std::string> getStrings(
  const ParamGetter & get, const std::string & name, const std::vector<std::string> & def)
{
  return get(name, rclcpp::ParameterValue(def)).get<std::vector<std::string>>();
}

bool within(const std::optional<rclcpp::Time> & t, const rclcpp::Time & now, double s)
{
  return t.has_value() && (now - *t).seconds() <= s;
}

// One soil set's parameters, soil_sets.<name>.*, with the built-in set as defaults.
// kc and kphi are read for the Bekker form, kappa_pa for the Wong-Reece form.
Params loadSoilSet(const ParamGetter & get, const std::string & name)
{
  Params p = *soilSet(name);
  const std::string pre = "soil_sets." + name + ".";
  const auto form = getString(
    get, pre + "pressure_form", p.pressure_form == PressureForm::kReece ? "reece" : "bekker");
  if (form == "bekker") {
    p.pressure_form = PressureForm::kBekker;
    p.kc = getDouble(get, pre + "kc", p.kc);
    p.kphi = getDouble(get, pre + "kphi", p.kphi);
  } else if (form == "reece") {
    p.pressure_form = PressureForm::kReece;
    p.kappa = getDouble(get, pre + "kappa_pa", p.kappa);
  } else {
    throw std::invalid_argument(pre + "pressure_form must be \"bekker\" or \"reece\"");
  }
  p.rho = getDouble(get, pre + "rho_kg_m3", p.rho);
  const char * passive_names[] = {"off", "drawbar", "drawbar_and_torque"};
  const auto passive = getString(
    get, pre + "grouser_passive", passive_names[static_cast<int>(p.grouser_passive)]);
  if (passive == "off") {
    p.grouser_passive = GrouserPassive::kOff;
  } else if (passive == "drawbar") {
    p.grouser_passive = GrouserPassive::kDrawbar;
  } else if (passive == "drawbar_and_torque") {
    p.grouser_passive = GrouserPassive::kDrawbarAndTorque;
  } else {
    throw std::invalid_argument(
            pre + "grouser_passive must be \"off\", \"drawbar\" or \"drawbar_and_torque\"");
  }
  p.n0 = getDouble(get, pre + "n0", p.n0);
  p.n1 = getDouble(get, pre + "n1", p.n1);
  p.c = getDouble(get, pre + "c", p.c);
  p.phi = getDouble(get, pre + "phi_deg", p.phi / kDegToRad) * kDegToRad;
  p.K = getDouble(get, pre + "K", p.K);
  p.c1 = getDouble(get, pre + "c1", p.c1);
  p.c2 = getDouble(get, pre + "c2", p.c2);
  p.c3 = getDouble(get, pre + "c3", p.c3);
  return p;
}

VehiclePreset loadVehicle(const ParamGetter & get, const std::string & name)
{
  VehiclePreset v = *vehiclePreset(name);
  const std::string pre = "vehicles." + name + ".";
  v.mass_kg = getDouble(get, pre + "mass_kg", v.mass_kg);
  v.wheel_r = getDouble(get, pre + "wheel_r", v.wheel_r);
  v.wheelbase_m = getDouble(get, pre + "wheelbase_m", v.wheelbase_m);
  v.com_x_from_rear_axle_m = getDouble(get, pre + "com_x_from_rear_axle_m", v.com_x_from_rear_axle_m);
  v.com_height_m = getDouble(get, pre + "com_height_m", v.com_height_m);
  return v;
}

std::string quotedList(const std::vector<std::string> & names)
{
  std::string out;
  for (const auto & n : names) {out += (out.empty() ? "\"" : ", \"") + n + "\"";}
  return out;
}

}  // namespace

std::optional<VehiclePreset> vehiclePreset(const std::string & name)
{
  if (name == "rosey1") {
    return VehiclePreset{16.01, 0.1515, 0.3747, 0.3747 / 2.0, 0.2209};
  }
  if (name == "rosey_dataset_2025") {
    return VehiclePreset{16.01, 0.1515, 0.3747, 0.3747 / 2.0, 0.2209};
  }
  if (name == "fitrosey_urdf") {
    return VehiclePreset{14.676, 0.150, 0.3762, 0.2279, 0.2716};
  }
  return std::nullopt;
}

std::vector<std::string> vehiclePresetNames()
{
  return {"rosey1", "rosey_dataset_2025", "fitrosey_urdf"};
}

RunnerConfig loadRunnerConfig(const ParamGetter & get)
{
  RunnerConfig r;
  CoreConfig & c = r.core;

  const bool enabled = getBool(get, "enabled", false);
  r.rate_hz = getDouble(get, "rate_hz", 10.0);
  const auto joint_names = getStrings(
    get, "joint_names", {"front_left_wheel_joint", "front_right_wheel_joint",
      "back_left_wheel_joint", "back_right_wheel_joint"});
  r.imu_topic = getString(get, "imu_topic", "/imu/data");
  c.gravity = getDouble(get, "gravity", 9.81);
  const auto kt = getDoubles(get, "kt_nm_per_a", {1.77, 1.77, 1.77, 1.77});
  const auto i0 = getDoubles(get, "i0_a", {0.15, 0.15, 0.15, 0.15});
  const auto axles = getStrings(get, "joint_axles", {"front", "front", "rear", "rear"});
  c.load_transfer = getBool(get, "load_transfer", false);
  c.omega_min = getDouble(get, "omega_min", 0.05);
  c.turn_bypass_threshold = getDouble(get, "turn_bypass_threshold", 0.05);
  c.moving_cmd_min = getDouble(get, "moving_cmd_min", 0.01);
  c.limiter.kp = getDouble(get, "kp", 2.0);
  c.limiter.ki = getDouble(get, "ki", 0.5);
  c.limiter.ki_bleed = getDouble(get, "ki_bleed", 1.0);
  c.limiter.k_min = getDouble(get, "k_min", 0.2);
  r.stale_timeout = getDouble(get, "stale_timeout", 0.5);
  c.frozen_cycles = static_cast<int>(getInt(get, "frozen_cycles", 10));
  const auto torque_source = getString(get, "torque_source", "current");
  c.effort_offset_nm = getDouble(get, "effort_offset_nm", 0.0);
  r.cmd_timeout = getDouble(get, "cmd_timeout", 0.5);
  r.imu_timeout = getDouble(get, "imu_timeout", 0.5);
  r.pitch_axis = getString(get, "pitch_axis", "pitch");
  r.pitch_sign = getDouble(get, "pitch_sign", 1.0);
  r.imu_orientation = getString(get, "imu_orientation", "standard");
  c.dig_in_slip = getDouble(get, "dig_in_slip", c.dig_in_slip);
  c.dig_in_current_a = getDouble(get, "dig_in_current_a", c.dig_in_current_a);
  c.dig_in_time_s = getDouble(get, "dig_in_time_s", c.dig_in_time_s);
  c.dig_in_stop = getBool(get, "dig_in_stop", c.dig_in_stop);
  c.current_max_a = getDouble(get, "current_max_a", c.current_max_a);
  c.current_hold_s = getDouble(get, "current_hold_s", c.current_hold_s);

  // Soil: soil_set names one of the sets under soil_sets.<name>.*; every set is declared so
  // the YAML can list them all. Built-in values (soilSet()) are the defaults.
  const auto soil_set_name = getString(get, "soil_set", "mlss_hopkins");
  std::optional<Params> chosen;
  for (const auto & name : soilSetNames()) {
    const Params s = loadSoilSet(get, name);
    if (name == soil_set_name) {chosen = s;}
  }
  if (!chosen) {
    throw std::invalid_argument("soil_set must be one of " + quotedList(soilSetNames()));
  }
  r.soil_set = soil_set_name;
  c.model = *chosen;

  // Vehicle: mass, COM and wheel radius from a named preset, all presets declared.
  const auto vehicle_name = getString(get, "vehicle", "rosey1");
  std::optional<VehiclePreset> vehicle;
  for (const auto & name : vehiclePresetNames()) {
    const VehiclePreset v = loadVehicle(get, name);
    if (name == vehicle_name) {vehicle = v;}
  }
  if (!vehicle) {
    throw std::invalid_argument("vehicle must be one of " + quotedList(vehiclePresetNames()));
  }
  r.vehicle = vehicle_name;
  c.mass_kg = vehicle->mass_kg;
  c.wheelbase_m = vehicle->wheelbase_m;
  c.com_x_from_rear_axle_m = vehicle->com_x_from_rear_axle_m;
  c.com_height_m = vehicle->com_height_m;

  Params & p = c.model;
  p.r = vehicle->wheel_r;
  p.gravity = c.gravity;
  p.n_grousers = static_cast<int>(getInt(get, "wheel.n_grousers", p.n_grousers));
  p.b = getDouble(get, "wheel.b", p.b);
  p.h = getDouble(get, "wheel.h", p.h);
  p.lambda_s = getDouble(get, "wheel.lambda_s", p.lambda_s);
  p.use_theta_prime = getBool(get, "use_theta_prime", p.use_theta_prime);
  p.n_int = static_cast<int>(getInt(get, "n_int", static_cast<int64_t>(p.n_int)));

  c.limiter.enabled = enabled;

  if (joint_names.size() != kt.size() || joint_names.size() != i0.size() ||
    joint_names.size() != axles.size())
  {
    throw std::invalid_argument(
            "joint_names, kt_nm_per_a, i0_a and joint_axles must have the same length");
  }
  for (size_t i = 0; i < joint_names.size(); ++i) {
    if (axles[i] != "front" && axles[i] != "rear") {
      throw std::invalid_argument("joint_axles entries must be \"front\" or \"rear\"");
    }
    c.wheels.push_back(WheelConfig{joint_names[i], kt[i], i0[i], axles[i] == "front"});
  }
  if (torque_source == "current") {
    c.torque_source = TorqueSource::kCurrent;
  } else if (torque_source == "effort") {
    c.torque_source = TorqueSource::kEffort;
  } else {
    throw std::invalid_argument("torque_source must be \"current\" or \"effort\"");
  }
  if (!(r.rate_hz > 0.0)) {throw std::invalid_argument("rate_hz must be > 0");}
  if (!(r.stale_timeout > 0.0)) {throw std::invalid_argument("stale_timeout must be > 0");}
  if (!(r.cmd_timeout > 1.0 / r.rate_hz)) {
    throw std::invalid_argument("cmd_timeout must be longer than one timer period");
  }
  if (!(r.imu_timeout > 0.0)) {throw std::invalid_argument("imu_timeout must be > 0");}
  if (r.pitch_axis != "pitch" && r.pitch_axis != "roll") {
    throw std::invalid_argument("pitch_axis must be \"pitch\" or \"roll\"");
  }
  if (r.pitch_sign != 1.0 && r.pitch_sign != -1.0) {
    throw std::invalid_argument("pitch_sign must be 1.0 or -1.0");
  }
  if (r.imu_orientation != "standard" && r.imu_orientation != "um7_enu") {
    throw std::invalid_argument("imu_orientation must be \"standard\" or \"um7_enu\"");
  }
  const auto err = c.validate();
  if (!err.empty()) {throw std::invalid_argument("traction_node parameters: " + err);}
  return r;
}

TractionRunner::TractionRunner(const RunnerConfig & config)
: config_(config),
  core_(config.core),
  wheel_inputs_(config.core.wheels.size())
{
  for (size_t i = 0; i < config_.core.wheels.size(); ++i) {
    wheel_index_[config_.core.wheels[i].joint_name] = i;
  }
}

void TractionRunner::onJointStates(
  const control_msgs::msg::DynamicJointState & msg, const rclcpp::Time & now)
{
  // Look wheels up by joint name, never by position in the message.
  for (auto & w : wheel_inputs_) {w.present = false;}
  const size_t n = std::min(msg.joint_names.size(), msg.interface_values.size());
  for (size_t j = 0; j < n; ++j) {
    const auto it = wheel_index_.find(msg.joint_names[j]);
    if (it == wheel_index_.end()) {continue;}
    const auto & iv = msg.interface_values[j];
    std::optional<double> velocity;
    std::optional<double> current;
    std::optional<double> effort;
    std::optional<double> position;
    const size_t m = std::min(iv.interface_names.size(), iv.values.size());
    for (size_t k = 0; k < m; ++k) {
      if (iv.interface_names[k] == "velocity") {velocity = iv.values[k];}
      if (iv.interface_names[k] == "current") {current = iv.values[k];}
      if (iv.interface_names[k] == "effort") {effort = iv.values[k];}
      if (iv.interface_names[k] == "position") {position = iv.values[k];}
    }
    auto & w = wheel_inputs_[it->second];
    w.present = velocity.has_value() && current.has_value();
    w.omega = velocity.value_or(0.0);
    w.current = current.value_or(0.0);
    w.has_effort = effort.has_value();
    w.effort = effort.value_or(0.0);
    w.has_position = position.has_value();
    w.position = position.value_or(0.0);
  }
  last_joint_time_ = now;
  joints_new_ = true;
}

void TractionRunner::onImu(const sensor_msgs::msg::Imu & msg, const rclcpp::Time & now)
{
  // orientation_covariance[0] == -1 means the message carries no orientation.
  if (msg.orientation_covariance[0] == -1.0) {return;}
  double x = msg.orientation.x;
  double y = msg.orientation.y;
  double z = msg.orientation.z;
  double w = msg.orientation.w;
  const double norm = std::sqrt(x * x + y * y + z * z + w * w);
  if (!(norm > 1e-6) || !std::isfinite(norm)) {return;}
  x /= norm; y /= norm; z /= norm; w /= norm;
  if (config_.imu_orientation == "um7_enu") {
    // published (w x y z) = (c b -d a) -> UM7 NED (a b c d) = (z x w -y) -> base_link (a b -c -d)
    const double a = z, b = x, c = w, d = -y;
    w = a; x = b; y = -c; z = -d;
  }

  const double roll = std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
  const double pitch = std::asin(std::clamp(2.0 * (w * y - z * x), -1.0, 1.0));
  tilt_cos_ = 1.0 - 2.0 * (x * x + y * y);
  pitch_ = config_.pitch_sign * (config_.pitch_axis == "roll" ? roll : pitch);
  last_imu_time_ = now;
}

void TractionRunner::onCmd(const geometry_msgs::msg::TwistStamped & msg, const rclcpp::Time & now)
{
  last_cmd_ = msg;
  last_cmd_time_ = now;
}

TickResult TractionRunner::tick(const rclcpp::Time & now, double dt)
{
  TickResult r;
  CycleInput & in = r.input;
  in.wheels = wheel_inputs_;
  in.joints_fresh = within(last_joint_time_, now, config_.stale_timeout);
  in.joints_new = joints_new_;
  joints_new_ = false;
  in.imu_fresh = within(last_imu_time_, now, config_.imu_timeout);
  in.tilt_cos = tilt_cos_;
  in.pitch = pitch_;
  in.have_command = last_cmd_.has_value() &&
    within(last_cmd_time_, now, config_.cmd_timeout - 1.0 / config_.rate_hz);
  in.cmd_linear_x = in.have_command ? last_cmd_->twist.linear.x : 0.0;
  in.cmd_angular_z = in.have_command ? last_cmd_->twist.angular.z : 0.0;
  in.dt = dt;

  r.output = core_.step(in);
  if (!last_cmd_.has_value()) {
    r.output.warnings.push_back("no command yet");
  } else if (!in.have_command) {
    r.output.warnings.push_back("command timed out, sending zero");
  }

  // Command: latest input with linear.x scaled, or zero if the input timed out.
  if (in.have_command) {
    r.cmd = *last_cmd_;
    r.cmd.twist.linear.x *= r.output.scale;
    if (r.output.stop) {r.cmd.twist.linear.x = 0.0;}   // latched dig-in
  } else if (last_cmd_.has_value()) {
    r.cmd.header.frame_id = last_cmd_->header.frame_id;
  }
  return r;
}

rosey_traction_msgs::msg::TractionState makeStateMsg(const CycleOutput & out, bool enabled)
{
  rosey_traction_msgs::msg::TractionState state;
  state.header.frame_id = "base_link";
  state.wheels.reserve(out.wheels.size());
  for (const auto & w : out.wheels) {
    rosey_traction_msgs::msg::WheelTraction m;
    m.joint_name = w.joint_name;
    m.omega = w.omega;
    m.current = w.current;
    m.torque = w.torque;
    m.effort_reported = w.effort_reported;
    m.load = w.load;
    m.slip_est = w.slip_est;
    m.theta_f = w.theta_f;
    m.s_max = w.s_max;
    m.t_max = w.t_max;
    m.estimate_valid = w.estimate_valid;
    m.limiting = w.limiting;
    state.wheels.push_back(m);
  }
  state.pitch = out.pitch;
  state.scale = out.scale;
  state.enabled = enabled;
  state.bypass_turning = out.bypass_turning;
  state.dig_in = out.dig_in;
  state.dig_in_stop = out.stop;
  state.status = out.status();
  return state;
}

}  // namespace rosey_traction
