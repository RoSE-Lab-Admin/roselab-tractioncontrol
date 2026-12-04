#include "rosey_traction/bag_replay.hpp"

#include <algorithm>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "control_msgs/msg/dynamic_joint_state.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rcl_yaml_param_parser/parser.h"
#include "rclcpp/parameter_map.hpp"
#include "rclcpp/serialization.hpp"
#include "rclcpp/serialized_message.hpp"
#include "rcutils/error_handling.h"
#include "rosbag2_cpp/reader.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace rosey_traction
{

namespace
{

constexpr char kJointTopic[] = "/dynamic_joint_states";
constexpr char kCmdTopic[] = "/cmd_vel";

std::string takeRclError()
{
  std::string e = rcutils_get_error_string().str;
  rcutils_reset_error();
  return e;
}

// Parameters set by ROS itself; `ros2 param dump` includes them, traction_node does not use them.
bool isRosParam(const std::string & name)
{
  return name == "use_sim_time" || name == "start_type_description_service" ||
         name.rfind("qos_overrides.", 0) == 0;
}

std::string fmt(double v)
{
  if (std::isnan(v)) {return "nan";}
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.10g", v);
  return buf;
}

std::string quoted(const std::string & s)
{
  std::string q = "\"";
  for (char ch : s) {
    if (ch == '"') {q += '"';}
    q += ch;
  }
  return q + "\"";
}

std::vector<std::string> splitStatus(const std::string & status)
{
  std::vector<std::string> parts;
  if (status == "ok") {return parts;}
  size_t start = 0;
  while (true) {
    const size_t pos = status.find("; ", start);
    parts.push_back(status.substr(start, pos - start));
    if (pos == std::string::npos) {break;}
    start = pos + 2;
  }
  return parts;
}

template<class MsgT>
MsgT deserialize(const rosbag2_storage::SerializedBagMessage & bag_msg)
{
  static rclcpp::Serialization<MsgT> serialization;
  rclcpp::SerializedMessage serialized(*bag_msg.serialized_data);
  MsgT msg;
  serialization.deserialize_message(&serialized, &msg);
  return msg;
}

}  // namespace

RunnerConfig loadRunnerConfigFromYaml(
  const std::string & yaml_path, const std::vector<std::string> & overrides,
  std::vector<std::string> * unused)
{
  using ParamsPtr = std::unique_ptr<rcl_params_t, void (*)(rcl_params_t *)>;
  const auto newParams = []() {
      rcl_params_t * p = rcl_yaml_node_struct_init(rcutils_get_default_allocator());
      if (p == nullptr) {throw std::runtime_error("cannot allocate the parameter parser");}
      return ParamsPtr(p, rcl_yaml_node_struct_fini);
    };

  std::map<std::string, rclcpp::ParameterValue> values;
  const auto collect = [&values](const rcl_params_t * params) {
      for (const auto & entry : rclcpp::parameter_map_from(params, "/traction_node")) {
        for (const auto & p : entry.second) {values[p.get_name()] = p.get_parameter_value();}
      }
    };

  if (!yaml_path.empty()) {
    auto params = newParams();
    if (!rcl_parse_yaml_file(yaml_path.c_str(), params.get())) {
      throw std::invalid_argument("cannot parse " + yaml_path + ": " + takeRclError());
    }
    collect(params.get());
  }
  // Each override is parsed on its own and replaces the file value. (Parsing it into the file's
  // structure would keep the old value next to the new one when the type differs.)
  for (const auto & o : overrides) {
    const size_t eq = o.find('=');
    if (eq == std::string::npos || eq == 0) {
      throw std::invalid_argument("override '" + o + "' is not name=value");
    }
    const std::string name = o.substr(0, eq);
    const std::string value = o.substr(eq + 1);
    auto params = newParams();
    if (!rcl_parse_yaml_value("traction_node", name.c_str(), value.c_str(), params.get())) {
      throw std::invalid_argument("cannot parse override '" + o + "': " + takeRclError());
    }
    collect(params.get());
  }

  std::set<std::string> used;
  const auto get = [&](const std::string & name, const rclcpp::ParameterValue & def) {
      used.insert(name);
      const auto it = values.find(name);
      if (it == values.end()) {return def;}
      const auto & v = it->second;
      if (v.get_type() == def.get_type()) {return v;}
      if (def.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE &&
        v.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
      {
        return rclcpp::ParameterValue(static_cast<double>(v.get<int64_t>()));
      }
      if (def.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY &&
        v.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY)
      {
        const auto ints = v.get<std::vector<int64_t>>();
        return rclcpp::ParameterValue(std::vector<double>(ints.begin(), ints.end()));
      }
      throw std::invalid_argument(
              "parameter '" + name + "' should be " + rclcpp::to_string(def.get_type()) +
              ", got " + rclcpp::to_string(v.get_type()));
    };
  const auto config = loadRunnerConfig(get);

  if (unused != nullptr) {
    unused->clear();
    for (const auto & kv : values) {
      if (used.count(kv.first) == 0 && !isRosParam(kv.first)) {unused->push_back(kv.first);}
    }
  }
  return config;
}

ReplayResult replayBag(
  const std::string & bag_uri, const RunnerConfig & config, const ReplayOptions & options)
{
  rosbag2_cpp::Reader reader;
  reader.open(bag_uri);

  std::map<std::string, std::string> types;
  for (const auto & tm : reader.get_all_topics_and_types()) {types[tm.name] = tm.type;}
  const auto expect = [&](const std::string & topic, const std::string & type, bool required) {
      const auto it = types.find(topic);
      if (it == types.end()) {
        if (required) {throw std::runtime_error("bag has no " + topic);}
        return false;
      }
      if (it->second != type) {
        throw std::runtime_error(topic + " is " + it->second + ", expected " + type);
      }
      return true;
    };
  expect(kJointTopic, "control_msgs/msg/DynamicJointState", true);
  const bool have_imu = expect(config.imu_topic, "sensor_msgs/msg/Imu", false);
  const bool have_cmd = expect(kCmdTopic, "geometry_msgs/msg/TwistStamped", false);
  std::string mocap_type;
  if (!options.mocap_topic.empty()) {
    const auto it = types.find(options.mocap_topic);
    if (it == types.end()) {throw std::runtime_error("bag has no " + options.mocap_topic);}
    mocap_type = it->second;
    if (mocap_type != "geometry_msgs/msg/PoseStamped" &&
      mocap_type != "geometry_msgs/msg/TransformStamped" &&
      mocap_type != "nav_msgs/msg/Odometry")
    {
      throw std::runtime_error(
              options.mocap_topic + " is " + mocap_type +
              "; supported: PoseStamped, TransformStamped, Odometry");
    }
  }

  std::ofstream csv;
  std::ofstream mocap_csv;
  if (!options.out_dir.empty()) {
    std::filesystem::create_directories(options.out_dir);
    csv.open(options.out_dir + "/traction.csv");
    csv << "t,joint,omega,current,effort,torque,load,slip_est,theta_f,valid,s_max,t_max,e,k,"
      "limiting,status,cmd_linear_x,out_linear_x,dig_in,dig_in_stop,cmd_angular_z,bypass_turning\n";
    if (!mocap_type.empty()) {
      mocap_csv.open(options.out_dir + "/mocap.csv");
      mocap_csv << "t,x,y,z,qx,qy,qz,qw\n";
    }
  }

  TractionRunner runner(config);
  const bool enabled = config.core.limiter.enabled;
  const size_t n_wheels = config.core.wheels.size();
  ReplayResult result;
  std::vector<size_t> valid_ticks(n_wheels, 0);
  size_t limiting_ticks = 0;
  size_t cut_ticks = 0;
  double min_k = std::numeric_limits<double>::infinity();
  std::map<std::string, size_t> warning_ticks;

  bool started = false;
  int64_t start_ns = 0;
  int64_t last_ns = 0;
  int64_t k = 0;
  int64_t next_tick = 0;
  const auto tickTime = [&](int64_t i) {
      return start_ns + std::llround(static_cast<double>(i) * 1e9 / config.rate_hz);
    };
  const auto rosTime = [](int64_t ns) {return rclcpp::Time(ns, RCL_ROS_TIME);};

  const auto doTick = [&](int64_t tns) {
      const double dt = (k == 0) ? 0.0 : 1.0 / config.rate_hz;
      const auto r = runner.tick(rosTime(tns), dt);
      const double t = static_cast<double>(tns - start_ns) * 1e-9;
      const auto & out = r.output;
      const std::string status = out.status();
      result.t.push_back(t);
      result.scale.push_back(out.scale);
      result.out_linear_x.push_back(r.cmd.twist.linear.x);

      bool any_limiting = false;
      for (size_t i = 0; i < out.wheels.size(); ++i) {
        const auto & w = out.wheels[i];
        if (w.estimate_valid) {++valid_ticks[i];}
        any_limiting = any_limiting || w.limiting;
        if (csv.is_open()) {
          csv << fmt(t) << ',' << w.joint_name << ',' << fmt(w.omega) << ',' << fmt(w.current) <<
            ',' << fmt(w.effort_reported) << ',' << fmt(w.torque) << ',' << fmt(w.load) << ',' <<
            fmt(w.slip_est) << ',' << fmt(w.theta_f) << ',' << (w.estimate_valid ? 1 : 0) <<
            ',' << fmt(w.s_max) << ',' << fmt(w.t_max) << ',' << fmt(out.error) << ',' <<
            fmt(out.scale) << ',' << (w.limiting ? 1 : 0) << ',' << quoted(status) << ',' <<
            fmt(r.input.cmd_linear_x) << ',' << fmt(r.cmd.twist.linear.x) << ',' <<
            (out.dig_in ? 1 : 0) << ',' << (out.stop ? 1 : 0) << ',' <<
            fmt(r.input.cmd_angular_z) << ',' << (out.bypass_turning ? 1 : 0) << '\n';
        }
      }
      if (any_limiting) {++limiting_ticks;}
      if (out.scale < 1.0) {++cut_ticks;}
      min_k = std::min(min_k, out.scale);
      for (const auto & wname : splitStatus(status)) {++warning_ticks[wname];}
      ++k;
      next_tick = tickTime(k);
    };

  while (reader.has_next()) {
    const auto msg = reader.read_next();
    const int64_t ns = msg->recv_timestamp;
    if (!started) {
      started = true;
      start_ns = ns;
      next_tick = ns;
    }
    // Ticks strictly before this message; a tick at the same time comes after it.
    while (next_tick < ns) {doTick(next_tick);}
    last_ns = std::max(last_ns, ns);

    const auto & topic = msg->topic_name;
    if (topic == kJointTopic) {
      runner.onJointStates(deserialize<control_msgs::msg::DynamicJointState>(*msg), rosTime(ns));
    } else if (have_imu && topic == config.imu_topic) {
      runner.onImu(deserialize<sensor_msgs::msg::Imu>(*msg), rosTime(ns));
    } else if (have_cmd && topic == kCmdTopic) {
      runner.onCmd(deserialize<geometry_msgs::msg::TwistStamped>(*msg), rosTime(ns));
    } else if (!mocap_type.empty() && topic == options.mocap_topic) {
      double p[3];
      double q[4];
      if (mocap_type == "geometry_msgs/msg/PoseStamped") {
        const auto m = deserialize<geometry_msgs::msg::PoseStamped>(*msg);
        p[0] = m.pose.position.x; p[1] = m.pose.position.y; p[2] = m.pose.position.z;
        q[0] = m.pose.orientation.x; q[1] = m.pose.orientation.y;
        q[2] = m.pose.orientation.z; q[3] = m.pose.orientation.w;
      } else if (mocap_type == "geometry_msgs/msg/TransformStamped") {
        const auto m = deserialize<geometry_msgs::msg::TransformStamped>(*msg);
        p[0] = m.transform.translation.x; p[1] = m.transform.translation.y;
        p[2] = m.transform.translation.z;
        q[0] = m.transform.rotation.x; q[1] = m.transform.rotation.y;
        q[2] = m.transform.rotation.z; q[3] = m.transform.rotation.w;
      } else {
        const auto m = deserialize<nav_msgs::msg::Odometry>(*msg);
        p[0] = m.pose.pose.position.x; p[1] = m.pose.pose.position.y;
        p[2] = m.pose.pose.position.z;
        q[0] = m.pose.pose.orientation.x; q[1] = m.pose.pose.orientation.y;
        q[2] = m.pose.pose.orientation.z; q[3] = m.pose.pose.orientation.w;
      }
      if (mocap_csv.is_open()) {
        mocap_csv << fmt(static_cast<double>(ns - start_ns) * 1e-9);
        for (double v : p) {mocap_csv << ',' << fmt(v);}
        for (double v : q) {mocap_csv << ',' << fmt(v);}
        mocap_csv << '\n';
      }
      ++result.mocap_rows;
    } else {
      continue;
    }
    ++result.message_counts[topic];
  }
  if (!started) {throw std::runtime_error("bag " + bag_uri + " has no messages");}
  while (next_tick <= last_ns) {doTick(next_tick);}
  result.start_ns = start_ns;

  if (!options.out_dir.empty()) {
    std::ofstream s(options.out_dir + "/summary.txt");
    const size_t ticks = result.t.size();
    const double period = 1.0 / config.rate_hz;
    s << "bag: " << bag_uri << '\n';
    if (!options.params_note.empty()) {s << "params: " << options.params_note << '\n';}
    s << "start (bag receive time, ns): " << start_ns << '\n';
    s << "duration: " << fmt(static_cast<double>(last_ns - start_ns) * 1e-9) << " s\n";
    s << "rate: " << fmt(config.rate_hz) << " Hz, ticks: " << ticks << '\n';
    s << "torque source: " <<
      (config.core.torque_source == TorqueSource::kEffort ? "effort" : "current") <<
      ", enabled: " << (enabled ? "true" : "false") << '\n';
    s << "vehicle: " << config.vehicle << ", soil set: " << config.soil_set <<
      ", load transfer: " << (config.core.load_transfer ? "true" : "false") << '\n';
    s << "shearing radius r_s: " << fmt(config.core.model.rs()) << " m\n";
    s << "messages used:";
    for (const auto & kv : result.message_counts) {s << ' ' << kv.first << '=' << kv.second;}
    s << '\n';
    if (!have_imu) {s << "note: no " << config.imu_topic << " in the bag (flat ground assumed)\n";}
    if (!have_cmd) {s << "note: no " << kCmdTopic << " in the bag\n";}
    s << "valid estimate fraction per wheel:\n";
    for (size_t i = 0; i < n_wheels; ++i) {
      s << "  " << config.core.wheels[i].joint_name << ": " <<
        fmt(ticks ? static_cast<double>(valid_ticks[i]) / static_cast<double>(ticks) : 0.0) <<
        '\n';
    }
    s << "time with a wheel limiting: " << fmt(static_cast<double>(limiting_ticks) * period) <<
      " s\n";
    s << "time with k < 1: " << fmt(static_cast<double>(cut_ticks) * period) << " s\n";
    s << "min k: " << fmt(ticks ? min_k : 1.0) << '\n';
    s << "warnings (ticks):\n";
    if (warning_ticks.empty()) {s << "  none\n";}
    for (const auto & kv : warning_ticks) {s << "  " << kv.first << ": " << kv.second << '\n';}
    if (!mocap_type.empty()) {
      s << "mocap: " << options.mocap_topic << " (" << mocap_type << "), " << result.mocap_rows <<
        " rows\n";
    }
  }
  return result;
}

}  // namespace rosey_traction
