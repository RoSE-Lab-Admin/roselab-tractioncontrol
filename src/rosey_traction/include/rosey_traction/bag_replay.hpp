// Offline replay of a recorded bag through TractionRunner (the node's input handling and
// per-cycle logic), for checking and tuning against real rover data.
//
// Messages are read in bag (receive time) order. TractionRunner gets each /dynamic_joint_states,
// IMU and /cmd_vel message at its receive time, and ticks every 1/rate_hz of bag time starting at
// the first message, exactly as the node's timer would. A message received at the same time as a
// tick is handled before it. The first tick has dt = 0, later ones dt = 1/rate_hz.
// Same bag and parameters give the same output.
//
// The replay is open loop: the wheels in the bag responded to the commands that were actually
// sent. With `enabled` true the trace shows what k would have been, not how the rover would
// have moved.

#ifndef ROSEY_TRACTION__BAG_REPLAY_HPP_
#define ROSEY_TRACTION__BAG_REPLAY_HPP_

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "rosey_traction/traction_runner.hpp"

namespace rosey_traction
{

// traction_node parameters from a params YAML file (traction.yaml, or `ros2 param dump` output),
// with "name=value" overrides parsed as YAML values (kp=4, kt_nm_per_a=[1.7,1.8,1.8,1.7]).
// Parameters are taken from the traction_node entry (and "/**"). Integer values are accepted
// for double parameters. Names in the file that traction_node does not use are listed in
// `unused` (if not null). Throws std::invalid_argument on a parse error, a wrong type or an
// out-of-range value.
RunnerConfig loadRunnerConfigFromYaml(
  const std::string & yaml_path, const std::vector<std::string> & overrides,
  std::vector<std::string> * unused = nullptr);

struct ReplayOptions
{
  std::string out_dir;      // write traction.csv, summary.txt (and mocap.csv) here; "" = none
  std::string mocap_topic;  // PoseStamped, TransformStamped or Odometry; "" = none
  std::string params_note;  // free text for summary.txt (params file and overrides)
};

struct ReplayResult
{
  int64_t start_ns = 0;            // receive time of the first message in the bag
  std::vector<double> t;           // tick times [s since start_ns]
  std::vector<double> scale;       // k per tick
  std::vector<double> out_linear_x;
  std::map<std::string, size_t> message_counts;  // per topic, messages used
  size_t mocap_rows = 0;
};

// Throws std::runtime_error if the bag cannot be read or has no /dynamic_joint_states.
ReplayResult replayBag(
  const std::string & bag_uri, const RunnerConfig & config, const ReplayOptions & options);

}  // namespace rosey_traction

#endif  // ROSEY_TRACTION__BAG_REPLAY_HPP_
