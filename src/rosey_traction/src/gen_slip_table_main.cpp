// gen_slip_table: write slip_table.h for a soil set, as section 4 of the Octave script does.
//
//   ros2 run rosey_traction gen_slip_table [--params file.yaml] [--set name=value]...
//                                          [--out slip_table.h] [--octave-header]
//                                          [--curves W] [--summary] [--wheels DEG,DEG,...]
//
// --params         traction_node parameters (default: the installed config/traction.yaml).
//                  Model, soil set, mass and gravity come from here.
// --set            override one parameter (as in replay_bag): --set soil_set=mlss_hopkins
//                  --set use_theta_prime=false
// --out            header to write (default: stdout)
// --octave-header  first line exactly as the Octave script writes it, for a byte-for-byte check
// --curves W       instead of the table, print entry angle, sinkage, DP and T at
//                  s = 0.1, 0.2, 0.3, 0.4 and the tractive-force knee, at load W [N]
// --summary        instead of the header, print S_MAX and the steepest feasible incline per load
// --wheels DEGS    instead of the header, print per-wheel load, s_max, t_max and the current
//                  at t_max (I = t_max/Kt + I0) at these uphill angles [deg], as traction_node
//                  computes them (load transfer only with --set load_transfer=true)

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "rosey_traction/bag_replay.hpp"
#include "rosey_traction/slip_table_gen.hpp"
#include "rosey_traction/slip_table_lookup.hpp"
#include "rosey_traction/traction_core.hpp"

namespace
{

void usage()
{
  std::cerr <<
    "usage: gen_slip_table [--params file.yaml] [--set name=value]... [--out file]\n"
    "                      [--octave-header] [--curves W] [--summary] [--wheels DEG,...]\n";
}

void printCurves(double w, const rosey_traction::Params & p, const rosey_traction::SlipTableSpec & spec)
{
  using rosey_traction::kDegToRad;
  std::printf("W = %.2f N\n   s   thf [deg]  z [mm]   DP [N]   T [N m]   FT [N]\n", w);
  for (double s : {0.1, 0.2, 0.3, 0.4}) {
    const auto thf = rosey_traction::solveEntryAngle(w, s, p, spec.entry_tol);
    if (!thf) {
      std::printf(" %.1f  beyond model range\n", s);
      continue;
    }
    const auto f = rosey_traction::wheelForces(*thf, s, p);
    std::printf(
      " %.1f  %8.3f  %7.2f  %7.3f  %8.4f  %7.3f\n", s, *thf / kDegToRad,
      1e3 * p.r * (1.0 - std::cos(*thf)), f.DP, f.T, f.FT);
  }
  rosey_traction::SlipTableSpec one = spec;
  one.loads_n = {w};
  one.alphas_deg = {0.0};
  const auto t = rosey_traction::generateSlipTable(p, one);
  std::printf("tractive-force knee (F_T = %.2f of max): s = %.2f\n", spec.knee_frac, t.s_max[0]);
}

void printSummary(const rosey_traction::SlipTable & t)
{
  std::printf("  W [N]  S_MAX  S_MIN at");
  for (double a : t.alphas_deg) {std::printf(" %5.0f", a);}
  std::printf(" deg  steepest feasible\n");
  for (size_t i = 0; i < t.loads_n.size(); ++i) {
    std::printf("  %5.1f  %5.2f          ", t.loads_n[i], t.s_max[i]);
    double steepest = std::nan("");
    for (size_t j = 0; j < t.alphas_deg.size(); ++j) {
      const double v = t.s_min[i][j];
      if (std::isnan(v)) {std::printf("     -");} else {std::printf(" %5.3f", v);}
      if (!std::isnan(v)) {steepest = t.alphas_deg[j];}
    }
    std::printf("      %s\n", std::isnan(steepest) ? "none" :
      (std::to_string(static_cast<int>(steepest)) + " deg").c_str());
  }
}

void printWheels(const rosey_traction::CoreConfig & c, const std::string & degs)
{
  using rosey_traction::kDegToRad;
  rosey_traction::SlipTableSpec spec;
  spec.mass_kg = c.mass_kg;
  spec.gravity = c.gravity;
  const rosey_traction::SlipLimits limits(rosey_traction::generateSlipTable(c.model, spec));
  std::printf("  uphill  wheel                     load [N]  s_max  t_max [N m]  I at t_max [A]\n");
  size_t pos = 0;
  while (pos < degs.size()) {
    const size_t comma = degs.find(',', pos);
    const double a = std::stod(degs.substr(pos, comma - pos));
    pos = (comma == std::string::npos) ? degs.size() : comma + 1;
    const auto loads = rosey_traction::wheelLoads(c, std::cos(a * kDegToRad), -a * kDegToRad);
    for (size_t i = 0; i < c.wheels.size(); ++i) {
      const double s_max = limits.sMax(loads[i]);
      const auto t_max = rosey_traction::torqueAt(loads[i], s_max, c.model);
      std::printf("  %4.0f    %-24s  %7.2f   %5.3f", a, c.wheels[i].joint_name.c_str(), loads[i],
        s_max);
      if (t_max) {
        std::printf("  %9.3f    %9.2f\n", *t_max, *t_max / c.wheels[i].kt + c.wheels[i].i0);
      } else {
        std::printf("  beyond model range\n");
      }
    }
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  std::string params, out;
  std::vector<std::string> overrides;
  bool octave_header = false;
  bool summary = false;
  std::string wheels;
  double curves_w = std::nan("");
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
      out = next();
    } else if (a == "--octave-header") {
      octave_header = true;
    } else if (a == "--summary") {
      summary = true;
    } else if (a == "--wheels") {
      wheels = next();
    } else if (a == "--curves") {
      curves_w = std::stod(next());
    } else if (a == "-h" || a == "--help") {
      usage();
      return 0;
    } else {
      std::cerr << "unknown argument " << a << '\n';
      usage();
      return 2;
    }
  }

  try {
    if (params.empty()) {
      params = ament_index_cpp::get_package_share_directory("rosey_traction") +
        "/config/traction.yaml";
    }
    std::vector<std::string> unused;
    const auto cfg = rosey_traction::loadRunnerConfigFromYaml(params, overrides, &unused);
    for (const auto & u : unused) {std::cerr << "warning: unused parameter " << u << '\n';}
    const auto & p = cfg.core.model;
    rosey_traction::SlipTableSpec spec;
    spec.mass_kg = cfg.core.mass_kg;
    spec.gravity = cfg.core.gravity;

    if (std::isfinite(curves_w)) {
      std::printf(
        "soil set %s, use_theta_prime %s\n", cfg.soil_set.c_str(),
        p.use_theta_prime ? "true" : "false");
      printCurves(curves_w, p, spec);
      return 0;
    }

    if (!wheels.empty()) {
      std::printf(
        "vehicle %s, soil set %s, load transfer %s\n", cfg.vehicle.c_str(), cfg.soil_set.c_str(),
        cfg.core.load_transfer ? "on" : "off");
      printWheels(cfg.core, wheels);
      return 0;
    }
    const auto table = rosey_traction::generateSlipTable(p, spec);
    if (summary) {
      const char * passive[] = {"off", "drawbar", "drawbar_and_torque"};
      std::printf(
        "vehicle %s (m %.3f kg, r %.4f m), soil set %s, use_theta_prime %s, grouser_passive %s\n",
        cfg.vehicle.c_str(), cfg.core.mass_kg, p.r, cfg.soil_set.c_str(),
        p.use_theta_prime ? "true" : "false", passive[static_cast<int>(p.grouser_passive)]);
      printSummary(table);
      return 0;
    }
    const std::string first = octave_header ? std::string(rosey_traction::kOctaveHeaderLine) :
      "// Auto-generated by gen_slip_table (vehicle " + cfg.vehicle + ", soil set " + cfg.soil_set +
      ", use_theta_prime " + (p.use_theta_prime ? "true" : "false") + "). Do not edit by hand.";
    const std::string text = rosey_traction::formatSlipTableHeader(table, first);
    if (out.empty()) {
      std::cout << text;
    } else {
      std::ofstream f(out);
      f << text;
      if (!f) {throw std::runtime_error("cannot write " + out);}
      std::cerr << "wrote " << out << '\n';
    }
  } catch (const std::exception & e) {
    std::cerr << "gen_slip_table: " << e.what() << '\n';
    return 1;
  }
  return 0;
}
