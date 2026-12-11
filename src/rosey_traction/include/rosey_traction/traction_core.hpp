// Per-cycle traction logic, without ROS. traction_node gathers the inputs from topics and
// calls TractionCore::step once per timer tick; the replay harness (test/replay_scenario.hpp)
// calls it directly.
//
// Per wheel (wheels are matched to telemetry by joint name in the node, never by index):
//   T   = Kt * (|I| - I0) * sign(omega)             (torque_source = kCurrent, the default)
//   T   = (|effort| - effort_offset) * sign(omega)   (torque_source = kEffort)
//   W   = per-wheel load from the COM position (wheelLoads below)
//   (theta_f, s) = SlipEstimator::estimate(W, T), warm-started from the wheel's last valid result
//   s_max = limits.sMax(W),  t_max = torqueAt(W, s_max)
// The slip limits are generated once at construction from the configured model and mass
// (generateSlipTable), so they always match the soil set and wheel in use.
//
// Load per wheel (L = wheelbase, a_r = COM ahead of the rear axle, a_f = L - a_r,
// h = COM height, tilt_cos from the IMU, alpha = nose-up pitch = -pitch, REP-103):
//   front axle = m*g*(a_r*tilt_cos - h*sin(alpha)) / L
//   rear axle  = m*g*(a_f*tilt_cos + h*sin(alpha)) / L
// The sin terms are used only with load_transfer (default false until the tilt test settles
// pitch_axis and pitch_sign); without it alpha = 0, the static split. Each axle load is clamped to
// [0, m*g*tilt_cos] (the front axle reaches 0 at static tip-over, atan(a_r/h) uphill) and split
// equally between that axle's wheels.
// No estimate this cycle (estimate_valid = false) when:
//   - telemetry is stale, missing or frozen
//   - |omega| < omega_min
//   - omega < 0: reversing. The current sign convention is not confirmed yet (bench test,
//     Phase 4), and the model is only validated for driving torque.
//   - |I| <= I0 (or |effort| <= effort_offset): no driving torque (mock hardware reports 0 here)
//   - the estimator fails
//
// Slip error, per wheel with a usable torque (forward, |omega| >= omega_min, T > 0), in slip units:
//   torque term  e_T = (T_i - t_max_i) / t_max_i * s_max_i
//   slip term    e_s = s_i - s_max_i                     (only if the estimate is valid)
//   e_i = max(e_T, e_s), or e_T alone when the estimate is invalid
// The torque term is the fractional torque excess over t_max scaled by s_max, so being 10%
// over t_max at s_max = 0.2 counts like being 0.02 over s_max.
// The torque term mainly backs up an invalid estimate. T rises with s, so with a valid estimate
// T > t_max and s > s_max happen together and the two terms agree in sign. The estimator fails
// most often at very high slip (T above T(W, 0.9)), and there the torque term still reports the
// excess instead of going silent.
// e = max over wheels, NaN when no wheel has a usable torque (the limiter then bleeds its
// integrator).
//
// Torque source. Current is the default. The hardware's effort interface is
// current * torque_constant with no I0 offset, which would bias slip estimates high, so with
// kEffort an offset (effort_offset_nm) is subtracted from |effort|. The effort value, when the
// interface exists, is always reported (WheelOutput::effort_reported) so both torques can be
// compared in recordings. A missing effort interface only matters with kEffort: then the wheel
// counts as missing, like a missing current with kCurrent.
//
// Frozen telemetry: on a serial timeout the hardware read() keeps its old values, so the
// broadcaster keeps publishing the same numbers. A new message counts toward "frozen" when
//   (a) some wheel reports |omega| >= omega_min but its joint position did not change since the
//       last message (it says it turns, but it does not move), or
//   (b) the rover is moving (some wheel has |omega| >= omega_min, or the command has
//       |linear.x| > moving_cmd_min) and every wheel's velocity, current and position are
//       exactly the same as in the last message.
// frozen_cycles such messages in a row mark the telemetry frozen. Position is what keeps a wheel
// at a steady speed from looking frozen: encoder speed and the 10 mA current steps can repeat for
// many messages, but the position keeps advancing. Without a position interface (has_position
// false) only (b) applies, on velocity and current. A wheel that is physically stalled reports
// omega near 0, so (a) does not fire for it.
//
// Current plausibility guard. A wheel current that is not finite or has |I| > current_max_a is
// a telemetry glitch, not a torque: the 2026 teleop data has one 104.6 A sample in 2.4 h (highest
// real value 7.6 A), and on a straight that one sample would drive k to k_min for about 2.8 s.
// Such a sample is replaced by the wheel's last good current (and effort) for up to
// current_hold_s, timed from the first bad cycle; the status says "<joint> current implausible,
// holding last good value". Past current_hold_s, or with no good sample yet, the wheel is left out
// (torque NaN, no estimate, no error term) and the status says "... wheel ignored", until a
// plausible sample arrives. WheelOutput::current always reports the current as received. The
// dig-in test uses the held value while holding, and the raw value once the wheel is ignored, so
// a current stuck far above the limit still counts toward dig-in (the conservative side).
// current_max_a is a PLACEHOLDER: set it just above the motor driver's current limit.
//
// Dig-in guard (Hopkins Section 5.12: above 20 deg RoSEy's rear wheels sank, the motors kept
// spinning, dug in and overheated). A cycle counts toward dig-in when the rover is commanded
// forward (have_command and cmd_linear_x > moving_cmd_min), the telemetry is usable, and some
// wheel has |current| > dig_in_current_a or a valid slip estimate > dig_in_slip (the slip test is
// skipped while the turn bypass is active: skid steering slips by design). After dig_in_time_s
// of such cycles in a row, dig_in is set and the status says "dig-in". It clears as soon as a
// cycle does not count. With dig_in_stop and enabled, the dig-in latches instead: stop is set
// (the runner sends linear.x = 0) until the incoming linear.x returns to zero
// (|cmd_linear_x| <= moving_cmd_min, or no command). Monitor mode never latches.
//
// Scale k:
//   - telemetry stale or frozen: k = 1, limiter reset
//   - |angular.z| > turn_bypass_threshold: k = 1, limiter reset, bypass_turning = true
//   - otherwise k = TractionLimiter::update(e, dt); with enabled = false that is always 1

#ifndef ROSEY_TRACTION__TRACTION_CORE_HPP_
#define ROSEY_TRACTION__TRACTION_CORE_HPP_

#include <optional>
#include <string>
#include <vector>

#include "rosey_traction/slip_estimator.hpp"
#include "rosey_traction/slip_table_lookup.hpp"
#include "rosey_traction/terramechanics.hpp"
#include "rosey_traction/traction_limiter.hpp"

namespace rosey_traction
{

enum class TorqueSource
{
  kCurrent,  // T = Kt * (|I| - I0) * sign(omega)
  kEffort,   // T = (|effort| - effort_offset_nm) * sign(omega)
};

struct WheelConfig
{
  std::string joint_name;
  double kt = 1.77;    // wheel torque per amp [N m/A]
  double i0 = 0.15;    // no-load current [A]
  bool front = true;   // on the front axle (false: rear axle)
};

struct CoreConfig
{
  std::vector<WheelConfig> wheels;
  // Vehicle. The defaults are the Octave reference rover (16.01 kg, COM centered between the
  // axles); traction.yaml selects a vehicle preset (rosey_urdf by default).
  double mass_kg = 16.01;
  double gravity = 9.81;
  double wheelbase_m = 0.3762;             // axle to axle
  double com_x_from_rear_axle_m = 0.1881;  // COM ahead of the rear axle
  double com_height_m = 0.2716;            // COM above the ground plane, used with load_transfer
  bool load_transfer = false;              // front/rear load transfer from pitch
  // Dig-in guard. dig_in_current_a is a PLACEHOLDER: set it from the wheel characterization and
  // the motor ratings.
  double dig_in_slip = 0.8;   // above the mlss_hopkins S_MAX of 0.60 to 0.72
  double dig_in_current_a = 4.0;
  double dig_in_time_s = 2.0;
  bool dig_in_stop = false;
  // Current plausibility guard (see above). current_max_a is a PLACEHOLDER.
  double current_max_a = 15.0;   // [A], |current| above this is a glitch
  double current_hold_s = 0.5;   // [s], how long a wheel's last good current is held
  double omega_min = 0.05;              // [rad/s]
  double turn_bypass_threshold = 0.05;  // [rad/s]
  double moving_cmd_min = 0.01;         // [m/s], command above this counts as moving (frozen guard)
  int frozen_cycles = 10;
  TorqueSource torque_source = TorqueSource::kCurrent;
  double effort_offset_nm = 0.0;        // subtracted from |effort| with kEffort [N m]
  LimiterConfig limiter;
  Params model;

  // Empty string if valid, otherwise a description of the first problem found.
  std::string validate() const;
};

struct WheelInput
{
  bool present = false;     // joint (with velocity and current) found in the latest telemetry
  double omega = 0.0;       // [rad/s]
  double current = 0.0;     // [A]
  bool has_effort = false;  // the joint also has an effort interface
  double effort = 0.0;      // [N m], hardware effort (current * torque_constant), if has_effort
  bool has_position = false;  // the joint also has a position interface
  double position = 0.0;      // [rad], if has_position
};

struct CycleInput
{
  std::vector<WheelInput> wheels;  // same order as CoreConfig::wheels
  bool joints_fresh = false;       // telemetry received within stale_timeout
  bool joints_new = false;         // a new telemetry message arrived since the last step
  bool imu_fresh = false;          // IMU received within its timeout
  double tilt_cos = 1.0;           // body z axis . world z axis, from the IMU
  double pitch = 0.0;              // [rad], reported only
  bool have_command = false;       // a /cmd_vel arrived within cmd_timeout
  double cmd_linear_x = 0.0;       // [m/s]
  double cmd_angular_z = 0.0;      // [rad/s]
  double dt = 0.0;                 // time since the last step [s]
};

struct WheelOutput
{
  std::string joint_name;
  double omega = 0.0;
  double current = 0.0;
  double torque = 0.0;     // from the configured torque source
  double effort_reported;  // hardware effort as received, NaN if the interface is missing
  double load = 0.0;
  double slip_est;      // NaN when !estimate_valid
  double theta_f;       // NaN when !estimate_valid
  double s_max;
  double t_max;         // NaN when the model has no solution at this load
  bool estimate_valid = false;
  bool limiting = false;   // this wheel's error e_i > 0
};

struct CycleOutput
{
  std::vector<WheelOutput> wheels;
  double pitch = 0.0;              // 0 when the IMU is stale
  double error = 0.0;              // slip error e fed to the limiter (NaN if none)
  double scale = 1.0;
  bool bypass_turning = false;
  bool dig_in = false;             // dig-in detected (or latched)
  bool stop = false;               // latched dig-in stop: send linear.x = 0
  std::vector<std::string> warnings;

  // "ok" or the warnings joined with "; ".
  std::string status() const;
};

// Load on each wheel [N], same order as config.wheels. pitch is REP-103 (positive nose down),
// used only with config.load_transfer.
std::vector<double> wheelLoads(const CoreConfig & config, double tilt_cos, double pitch);

class TractionCore
{
public:
  explicit TractionCore(const CoreConfig & config);

  CycleOutput step(const CycleInput & in);

  void reset();
  void setEnabled(bool enabled);
  const CoreConfig & config() const {return config_;}
  const TractionLimiter & limiter() const {return limiter_;}
  const SlipLimits & limits() const {return limits_;}

private:
  bool updateFrozen(const CycleInput & in);

  CoreConfig config_;
  SlipEstimator estimator_;
  SlipLimits limits_;
  TractionLimiter limiter_;
  std::vector<std::optional<WarmStart>> warm_;
  std::vector<WheelInput> last_inputs_;
  // Current plausibility guard, per wheel: last plausible sample, and how long the current has
  // been implausible (nullopt: it is plausible).
  struct GoodSample
  {
    double current = 0.0;
    double effort = 0.0;
  };
  std::vector<std::optional<GoodSample>> last_good_;
  std::vector<std::optional<double>> bad_time_;
  int frozen_count_ = 0;
  double dig_in_time_ = 0.0;   // how long the dig-in condition has held [s]
  bool dig_in_latched_ = false;
};

}  // namespace rosey_traction

#endif  // ROSEY_TRACTION__TRACTION_CORE_HPP_
