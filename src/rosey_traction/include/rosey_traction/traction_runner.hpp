// TractionRunner: the input handling and per-tick logic of traction_node, without a ROS node.
//
// traction_node feeds it messages as they arrive and calls tick() from its timer. replay_bag
// feeds it messages from a bag in bag-time order and calls tick() every 1/rate_hz of bag time.
// Both go through this one class, so a replay steps TractionCore exactly as the node did.
//
// Parameters are read through a getter, so the node can declare them and the replay tool can
// read them from a params YAML file with the same names, defaults and checks.
//
// IMU convention. The UM7 publishes on imu_link, which is mounted aligned with base_link
// (URDF rpy 0 0 0), with the orientation converted to ENU (tf_ned_to_enu: true). In REP-103
// base_link has x forward, y left, z up, so ZYX Euler angles from the quaternion give
//   roll  = rotation about x,  pitch = rotation about y (positive pitch = nose DOWN).
// The normal load uses tilt_cos = cos(roll) * cos(pitch) = 1 - 2 (qx^2 + qy^2), the vertical
// component of the body z axis. On a pure incline this equals cos(pitch), and it does not
// depend on which axis is called pitch. That matters because um7_driver remaps the quaternion
// and swaps roll and pitch in its rpy output, and the mounting has not been checked on the
// bench yet. The reported pitch is configurable (pitch_axis: "pitch" or "roll", pitch_sign)
// until the Phase 4 tilt test settles it.
//
// imu_orientation: "um7_enu" undoes um7_driver's ENU quaternion. With tf_ned_to_enu: true
// (rosey_bringup um7.yaml) the driver publishes the UM7's NED quaternion (a b c d, a = scalar)
// as w = c, x = b, y = -d, z = a (um7_driver.cpp publish_msgs). That is a reordering, not a
// rotation: on level ground 1 - 2 (x^2 + y^2) = 1 - 2 (b^2 + d^2) is about cos(heading), so the
// rover reads as tipped by its compass heading. Facing more than 90 deg from north, tilt_cos is
// negative and every wheel load clamps to 0 (2026 teleop bags: 5 to 173 deg read on level
// ground, median 86 deg; PROGRESS.md 2026-12-07). The runner recovers
// (a b c d) = (z x w -y) and uses the base_link form (w x y z) = (a b -c -d), the driver's own
// ROBOT_FRAME conversion: roll and pitch then match the UM7 accelerometer within 0.1 to 0.4 deg
// on those bags. "standard" takes the quaternion as published (REP-103), for any other source.
//
// Command timeout. The output goes to zero no later than cmd_timeout after the last input: the
// input counts as fresh only while it is at most (cmd_timeout - one timer period) old, so the
// last non-zero output is never older than cmd_timeout.

#ifndef ROSEY_TRACTION__TRACTION_RUNNER_HPP_
#define ROSEY_TRACTION__TRACTION_RUNNER_HPP_

#include <functional>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "control_msgs/msg/dynamic_joint_state.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/parameter_value.hpp"
#include "rclcpp/time.hpp"
#include "rosey_traction/traction_core.hpp"
#include "rosey_traction_msgs/msg/traction_state.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace rosey_traction
{

struct RunnerConfig
{
  CoreConfig core;
  double rate_hz = 10.0;
  double stale_timeout = 0.5;  // [s] /dynamic_joint_states age limit
  double cmd_timeout = 0.5;    // [s]
  double imu_timeout = 0.5;    // [s]
  std::string imu_topic = "/imu/data";
  std::string pitch_axis = "pitch";
  double pitch_sign = 1.0;
  std::string imu_orientation = "standard";   // "standard" or "um7_enu" (see above)
  std::string soil_set = "mlss_hopkins";   // soil set in core.model
  std::string vehicle = "rosey1";  // vehicle preset in core (mass, COM) and core.model.r
};

// Vehicle presets (traction.yaml vehicles.<name>.*):
//   rosey1:             the rover under test (Rosey 1, Ayo 2026-12-11), as documented by Hopkins
//                       (dissertation Section 5.3.1): 16.01 kg, r 0.1515 m, 703.7 x 422.0 x
//                       405.2 mm, COM 354.7 mm from the front (centred within 3 mm) and 220.9 mm
//                       up. Axle spacing 0.3747 m = 703.7 mm less two grouser-tip radii
//                       (151.5 + 13 mm); MEASURE. Its mast camera over the rear wheels is not in
//                       these numbers: weigh each axle (PI_GUIDE Step 9, W0) and update.
//   rosey_dataset_2025: the same rover as configured for Hopkins' 2025 mobility dataset (same
//                       numbers; kept separate so dataset replays do not move when rosey1 is
//                       updated from the weighing).
//   fitrosey_urdf:      FitRosey (Rosey 2), from rosey_description's roseybot_description.urdf.xacro
//                       (scripts/urdf_mass_props.py; software_urdf_vehicle keeps them in step).
//                       The default until 2026-12-11; not the rover under test.
struct VehiclePreset
{
  double mass_kg;
  double wheel_r;
  double wheelbase_m;
  double com_x_from_rear_axle_m;
  double com_height_m;
};
std::optional<VehiclePreset> vehiclePreset(const std::string & name);
std::vector<std::string> vehiclePresetNames();

// Returns the value of parameter `name`, or `default_value` if it is not set. The node passes
// rclcpp::Node::declare_parameter.
using ParamGetter = std::function<rclcpp::ParameterValue(
      const std::string & name, const rclcpp::ParameterValue & default_value)>;

// Reads every traction_node parameter through `get` and checks it.
// Throws std::invalid_argument with a description if a value is out of range.
RunnerConfig loadRunnerConfig(const ParamGetter & get);

struct TickResult
{
  CycleInput input;    // what TractionCore was given
  CycleOutput output;  // what it returned, plus "no command yet" / "command timed out" warnings
  geometry_msgs::msg::TwistStamped cmd;  // command to publish (header.stamp not set)
};

class TractionRunner
{
public:
  explicit TractionRunner(const RunnerConfig & config);

  // Message handlers. `now` is the receive time (node clock, or bag receive time in a replay).
  void onJointStates(const control_msgs::msg::DynamicJointState & msg, const rclcpp::Time & now);
  void onImu(const sensor_msgs::msg::Imu & msg, const rclcpp::Time & now);
  void onCmd(const geometry_msgs::msg::TwistStamped & msg, const rclcpp::Time & now);

  // One control cycle at time `now`, `dt` seconds after the previous one (0 for the first).
  TickResult tick(const rclcpp::Time & now, double dt);

  void setEnabled(bool enabled) {core_.setEnabled(enabled);}
  const RunnerConfig & config() const {return config_;}
  const TractionCore & core() const {return core_;}

private:
  RunnerConfig config_;
  TractionCore core_;

  std::unordered_map<std::string, size_t> wheel_index_;
  std::vector<WheelInput> wheel_inputs_;
  std::optional<rclcpp::Time> last_joint_time_;
  bool joints_new_ = false;

  double tilt_cos_ = 1.0;
  double pitch_ = 0.0;
  std::optional<rclcpp::Time> last_imu_time_;

  std::optional<geometry_msgs::msg::TwistStamped> last_cmd_;
  std::optional<rclcpp::Time> last_cmd_time_;
};

// /traction/state message for one tick.
rosey_traction_msgs::msg::TractionState makeStateMsg(const CycleOutput & out, bool enabled);

}  // namespace rosey_traction

#endif  // ROSEY_TRACTION__TRACTION_RUNNER_HPP_
