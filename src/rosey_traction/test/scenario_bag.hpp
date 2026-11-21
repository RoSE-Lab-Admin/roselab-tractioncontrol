// Writes the slip-ramp scenario (replay_scenario.hpp) as a bag, the way the node would see it:
// at every scenario step one /dynamic_joint_states (position, velocity and current per wheel), one
// /imu/data (flat) and one /cmd_vel message, all at the step time. With a mocap topic it also
// writes a PoseStamped whose x advances at the true ground speed v = (1 - s_true) * r_s * omega,
// so the kinematic slip from mocap equals the prescribed slip.
// Used by software_replay_bag and by `replay_sim --bag`.

#ifndef ROSEY_TRACTION__TEST__SCENARIO_BAG_HPP_
#define ROSEY_TRACTION__TEST__SCENARIO_BAG_HPP_

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "control_msgs/msg/dynamic_joint_state.hpp"
#include "control_msgs/msg/interface_value.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/time.hpp"
#include "rosbag2_cpp/writer.hpp"
#include "rosbag2_storage/storage_options.hpp"
#include "sensor_msgs/msg/imu.hpp"

#include "replay_scenario.hpp"

namespace replay
{

constexpr int64_t kBagStartNs = 1000000000000;  // 1000 s; any positive time works

inline void writeScenarioBag(
  const std::string & uri, const std::vector<Row> & rows,
  const rosey_traction::CoreConfig & core, const Options & opt,
  const std::string & mocap_topic = "")
{
  rosbag2_cpp::Writer writer;
  rosbag2_storage::StorageOptions storage;
  storage.uri = uri;
  storage.storage_id = "mcap";
  writer.open(storage);

  const int64_t step_ns = std::llround(1e9 / opt.rate_hz);
  const double dt = 1.0 / opt.rate_hz;
  double x = 0.0;
  double wheel_angle = 0.0;  // joint position, advancing with omega like a real encoder
  for (size_t k = 0; k < rows.size(); ++k) {
    const auto & row = rows[k];
    const rclcpp::Time t(kBagStartNs + static_cast<int64_t>(k) * step_ns, RCL_ROS_TIME);

    control_msgs::msg::DynamicJointState js;
    js.header.stamp = t;
    for (size_t i = 0; i < core.wheels.size(); ++i) {
      js.joint_names.push_back(core.wheels[i].joint_name);
      control_msgs::msg::InterfaceValue iv;
      iv.interface_names = {"position", "velocity", "current"};
      iv.values = {wheel_angle, row.omega, row.currents[i]};
      js.interface_values.push_back(iv);
    }
    writer.write(js, "/dynamic_joint_states", t);

    sensor_msgs::msg::Imu imu;  // identity orientation: flat ground
    imu.header.stamp = t;
    imu.orientation.w = 1.0;
    writer.write(imu, "/imu/data", t);

    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = t;
    cmd.twist.linear.x = opt.cmd_x;
    writer.write(cmd, "/cmd_vel", t);

    wheel_angle += row.omega * dt;
    if (!mocap_topic.empty()) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header.stamp = t;
      pose.pose.position.x = x;
      pose.pose.orientation.w = 1.0;
      writer.write(pose, mocap_topic, t);
      x += (1.0 - row.s_true) * core.model.rs() * row.omega * dt;
    }
  }
}

}  // namespace replay

#endif  // ROSEY_TRACTION__TEST__SCENARIO_BAG_HPP_
