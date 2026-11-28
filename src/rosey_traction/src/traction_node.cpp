// traction_node: estimates per-wheel slip from motor current (or, with torque_source "effort",
// the hardware effort interface) and scales the forward speed command. The per-cycle logic is in
// TractionCore and the input handling in TractionRunner (shared with replay_bag); this file is
// the ROS plumbing.
//
//   /cmd_vel (TwistStamped) ─▶ traction_node ─▶ /traction/cmd_vel ─▶ roseybot_base_controller
//   /dynamic_joint_states  ─┤                └▶ /traction/state (rosey_traction_msgs/TractionState)
//   imu_topic (Imu)        ─┘
//
// The output command is published on every timer tick from the latest input, restamped with the
// current time. It goes to zero no later than cmd_timeout after the last input (see
// traction_runner.hpp). Restamping means diff_drive's own cmd_vel_timeout no longer catches a
// silent input, so that check is the one that does. If this node stops, nothing is published and
// diff_drive's cmd_vel_timeout stops the wheels.

#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "control_msgs/msg/dynamic_joint_state.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosey_traction/traction_runner.hpp"
#include "rosey_traction_msgs/msg/traction_state.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace rosey_traction
{

class TractionNode : public rclcpp::Node
{
public:
  TractionNode()
  : Node("traction_node")
  {
    const auto config = loadRunnerConfig(
      [this](const std::string & name, const rclcpp::ParameterValue & def) {
        return declare_parameter(name, def);
      });
    runner_ = std::make_unique<TractionRunner>(config);

    const auto sensor_qos = rclcpp::SensorDataQoS();
    joint_sub_ = create_subscription<control_msgs::msg::DynamicJointState>(
      "/dynamic_joint_states", sensor_qos,
      [this](control_msgs::msg::DynamicJointState::ConstSharedPtr msg) {
        runner_->onJointStates(*msg, now());
      });
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      config.imu_topic, sensor_qos,
      [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {runner_->onImu(*msg, now());});
    cmd_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      "/cmd_vel", rclcpp::SystemDefaultsQoS(),
      [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {runner_->onCmd(*msg, now());});

    cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
      "/traction/cmd_vel", rclcpp::SystemDefaultsQoS());
    state_pub_ = create_publisher<rosey_traction_msgs::msg::TractionState>(
      "/traction/state", rclcpp::SystemDefaultsQoS());

    const auto period = std::chrono::duration<double>(1.0 / config.rate_hz);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period), [this]() {onTimer();});

    // Only "enabled" can change at runtime (ros2 param set /traction_node enabled true), so the
    // closed loop can be switched on and off without a restart. Everything else needs a restart.
    param_check_ = add_on_set_parameters_callback(
      [](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto & p : params) {
          if (p.get_name() == "enabled" && p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
            continue;
          }
          result.successful = false;
          result.reason = "only 'enabled' (bool) can change at runtime; restart to change '" +
            p.get_name() + "'";
        }
        return result;
      });
    param_apply_ = add_post_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        for (const auto & p : params) {
          if (p.get_name() == "enabled") {
            runner_->setEnabled(p.as_bool());
            logMode();
          }
        }
      });

    RCLCPP_INFO(
      get_logger(), "traction_node: %zu wheels, %.1f Hz, imu '%s', mass %.2f kg, torque from %s",
      config.core.wheels.size(), config.rate_hz, config.imu_topic.c_str(), config.core.mass_kg,
      config.core.torque_source == TorqueSource::kEffort ? "effort interface" : "motor current");
    RCLCPP_INFO(
      get_logger(), "vehicle '%s': r %.4f m, wheelbase %.4f m, COM %.4f m ahead of the rear axle, "
      "%.4f m high, load transfer %s", config.vehicle.c_str(), config.core.model.r,
      config.core.wheelbase_m, config.core.com_x_from_rear_axle_m, config.core.com_height_m,
      config.core.load_transfer ? "on" : "off");
    const char * passive[] = {"off", "drawbar", "drawbar and torque"};
    RCLCPP_INFO(
      get_logger(), "soil set '%s' (%s pressure form), shear from %s, grouser passive force %s; "
      "slip limits generated for this model", config.soil_set.c_str(),
      config.core.model.pressure_form == PressureForm::kReece ? "Wong-Reece" : "Bekker",
      config.core.model.use_theta_prime ? "theta_f' (lug entry)" : "theta_f",
      passive[static_cast<int>(config.core.model.grouser_passive)]);
    RCLCPP_INFO(
      get_logger(), "dig-in guard: slip > %.2f or current > %.2f A for %.1f s while driving "
      "forward, %s", config.core.dig_in_slip, config.core.dig_in_current_a,
      config.core.dig_in_time_s, config.core.dig_in_stop ? "stops (when enabled)" : "flag only");
    logMode();
  }

private:
  bool enabled() const {return runner_->core().config().limiter.enabled;}

  void logMode()
  {
    if (enabled()) {
      RCLCPP_WARN(get_logger(), "closed loop ENABLED: linear.x is scaled by the traction limiter");
    } else {
      RCLCPP_INFO(get_logger(), "monitor mode: estimates only, commands pass through unchanged");
    }
  }

  void onTimer()
  {
    const auto t = now();
    const auto steady = std::chrono::steady_clock::now();
    const double dt = last_tick_ ?
      std::chrono::duration<double>(steady - *last_tick_).count() : 0.0;
    last_tick_ = steady;

    auto r = runner_->tick(t, dt);
    r.cmd.header.stamp = t;
    cmd_pub_->publish(r.cmd);

    auto state = makeStateMsg(r.output, enabled());
    state.header.stamp = t;
    state_pub_->publish(state);

    if (state.status != last_status_) {
      if (state.status == "ok") {
        RCLCPP_INFO(get_logger(), "status: ok");
      } else {
        RCLCPP_WARN(get_logger(), "status: %s", state.status.c_str());
      }
      last_status_ = state.status;
    }
  }

  std::unique_ptr<TractionRunner> runner_;
  std::optional<std::chrono::steady_clock::time_point> last_tick_;
  std::string last_status_;

  rclcpp::Subscription<control_msgs::msg::DynamicJointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Publisher<rosey_traction_msgs::msg::TractionState>::SharedPtr state_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_check_;
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr param_apply_;
};

}  // namespace rosey_traction

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int ret = 0;
  try {
    rclcpp::spin(std::make_shared<rosey_traction::TractionNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("traction_node"), "%s", e.what());
    ret = 1;
  }
  rclcpp::shutdown();
  return ret;
}
