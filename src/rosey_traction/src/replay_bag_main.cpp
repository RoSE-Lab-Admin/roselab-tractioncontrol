// replay_bag: run a recorded bag through the traction logic offline. See bag_replay.hpp.
//
//   ros2 run rosey_traction replay_bag <bag> [--params file.yaml] [--set name=value]...
//                                      [--out dir] [--mocap-topic topic]
//
// --params      traction_node parameters (default: the installed config/traction.yaml). For an
//               exact replay use the params.yaml that record_run.sh saved next to the bag.
// --set         override one parameter, value parsed as YAML (repeatable):
//               --set kp=4 --set kt_nm_per_a=[1.7,1.8,1.8,1.7] --set enabled=true
// --out         output folder (default: <bag>_replay)
// --mocap-topic write mocap.csv from this topic (PoseStamped, TransformStamped or Odometry)
//
// Outputs: traction.csv (one row per tick per wheel), summary.txt, and mocap.csv if requested.

#include <cstdlib>
#include <exception>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "rosey_traction/bag_replay.hpp"

namespace
{

void usage()
{
  std::cerr <<
    "usage: replay_bag <bag> [--params file.yaml] [--set name=value]... [--out dir]\n"
    "                  [--mocap-topic topic]\n";
}

}  // namespace

int main(int argc, char ** argv)
{
  std::string bag;
  std::string params;
  std::vector<std::string> overrides;
  rosey_traction::ReplayOptions options;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    const auto next = [&]() -> std::string {
        if (i + 1 >= argc) {
          usage();
          std::exit(2);
        }
        return argv[++i];
      };
    if (a == "--params") {
      params = next();
    } else if (a == "--set") {
      overrides.push_back(next());
    } else if (a == "--out") {
      options.out_dir = next();
    } else if (a == "--mocap-topic") {
      options.mocap_topic = next();
    } else if (a == "-h" || a == "--help") {
      usage();
      return 0;
    } else if (!a.empty() && a[0] == '-') {
      std::cerr << "unknown option " << a << '\n';
      usage();
      return 2;
    } else if (bag.empty()) {
      bag = a;
    } else {
      usage();
      return 2;
    }
  }
  if (bag.empty()) {
    usage();
    return 2;
  }

  try {
    if (params.empty()) {
      params = ament_index_cpp::get_package_share_directory("rosey_traction") +
        "/config/traction.yaml";
    }
    if (options.out_dir.empty()) {
      std::string base = bag;
      while (base.size() > 1 && base.back() == '/') {base.pop_back();}
      options.out_dir = base + "_replay";
    }
    options.params_note = params;
    for (const auto & o : overrides) {options.params_note += " --set " + o;}

    std::vector<std::string> unused;
    const auto config = rosey_traction::loadRunnerConfigFromYaml(params, overrides, &unused);
    for (const auto & name : unused) {
      std::cerr << "warning: parameter '" << name << "' is not used by traction_node\n";
    }
    const auto result = rosey_traction::replayBag(bag, config, options);
    std::cout << "replayed " << result.t.size() << " ticks";
    if (!options.mocap_topic.empty()) {std::cout << ", " << result.mocap_rows << " mocap rows";}
    std::cout << "\noutput: " << options.out_dir << '\n';
    std::ifstream summary(options.out_dir + "/summary.txt");
    std::cout << summary.rdbuf();
  } catch (const std::exception & e) {
    std::cerr << "replay_bag: " << e.what() << '\n';
    return 1;
  }
  return 0;
}
