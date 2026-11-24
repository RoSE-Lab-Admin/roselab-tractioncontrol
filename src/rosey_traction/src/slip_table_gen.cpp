// Port of section 4 of docs/traction/reference/rosey_terramechanics_octave.m, with
// slipCurves, firstCrossing and exportHeader. Comments name the Octave pieces.

#include "rosey_traction/slip_table_gen.hpp"

#include <cmath>
#include <cstdio>
#include <limits>
#include <sstream>

namespace rosey_traction
{

namespace
{

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

struct Curves
{
  std::vector<double> ft, dp;
};

// slipCurves: NaN where the load is beyond the model range.
Curves slipCurves(double w, const std::vector<double> & s_grid, const Params & p, double tol)
{
  Curves c{std::vector<double>(s_grid.size(), kNaN), std::vector<double>(s_grid.size(), kNaN)};
  for (size_t k = 0; k < s_grid.size(); ++k) {
    const auto thf = solveEntryAngle(w, s_grid[k], p, tol);
    if (!thf) {continue;}
    const auto f = wheelForces(*thf, s_grid[k], p);
    c.ft[k] = f.FT;
    c.dp[k] = f.DP;
  }
  return c;
}

// firstCrossing: smallest s where y(s) >= target, linearly interpolated. NaN if never reached.
double firstCrossing(const std::vector<double> & s, const std::vector<double> & y, double target)
{
  for (size_t k = 0; k < y.size(); ++k) {
    if (y[k] >= target) {   // false for NaN, as in Octave
      if (k == 0) {return s[0];}
      return s[k - 1] + (target - y[k - 1]) * (s[k] - s[k - 1]) / (y[k] - y[k - 1]);
    }
  }
  return kNaN;
}

// Octave sind: sin(x/180*pi), exactly 0 at multiples of 180.
double sind(double deg)
{
  const double i = deg / 180.0;
  return (i == std::floor(i)) ? 0.0 : std::sin(i * kPi);
}

void appendList(std::ostringstream & out, const std::vector<double> & v, const char * fmt)
{
  char buf[64];
  for (size_t i = 0; i < v.size(); ++i) {
    const double x = std::isnan(v[i]) ? -1.0 : v[i];
    std::snprintf(buf, sizeof(buf), fmt, x);
    out << (i ? ", " : "") << buf;
  }
}

}  // namespace

SlipTable generateSlipTable(const Params & p, const SlipTableSpec & spec)
{
  std::vector<double> s_grid(static_cast<size_t>(spec.n_slip));
  for (int k = 0; k < spec.n_slip; ++k) {s_grid[static_cast<size_t>(k)] = k * spec.s_step;}

  SlipTable t;
  t.loads_n = spec.loads_n;
  t.alphas_deg = spec.alphas_deg;
  for (double w : spec.loads_n) {
    const Curves c = slipCurves(w, s_grid, p, spec.entry_tol);
    // tractiveKnee: idx = find(C.FT >= kneeFrac*max(C.FT), 1, 'first'); max ignores NaN.
    double ft_max = -std::numeric_limits<double>::infinity();
    for (double f : c.ft) {
      if (std::isfinite(f) && f > ft_max) {ft_max = f;}
    }
    double s_hi = kNaN;
    for (size_t k = 0; k < c.ft.size(); ++k) {
      if (c.ft[k] >= spec.knee_frac * ft_max) {
        s_hi = s_grid[k];
        break;
      }
    }
    t.s_max.push_back(s_hi);
    std::vector<double> row;
    for (double a : spec.alphas_deg) {
      const double dp_req = spec.mass_kg * spec.gravity * sind(a) / spec.n_wheels;
      double s_lo = firstCrossing(s_grid, c.dp, dp_req);
      if (s_lo > s_hi || std::isnan(s_hi)) {s_lo = kNaN;}   // infeasible
      row.push_back(s_lo);
    }
    t.s_min.push_back(row);
  }
  return t;
}

// exportHeader
std::string formatSlipTableHeader(const SlipTable & t, const std::string & first_line)
{
  std::ostringstream out;
  out << first_line << "\n#pragma once\n\n";
  out << "constexpr int N_LOAD = " << t.loads_n.size() << ";\nconstexpr int N_ALPHA = "
      << t.alphas_deg.size() << ";\n\n";
  out << "constexpr float LOAD_GRID_N[N_LOAD] = {";
  appendList(out, t.loads_n, "%.2ff");
  out << "};\nconstexpr float ALPHA_GRID_DEG[N_ALPHA] = {";
  appendList(out, t.alphas_deg, "%.2ff");
  out << "};\nconstexpr float S_MAX[N_LOAD] = {";
  appendList(out, t.s_max, "%.4ff");
  out << "};\n\n// S_MIN[load][incline], -1 marks an infeasible combination\n";
  out << "constexpr float S_MIN[N_LOAD][N_ALPHA] = {\n";
  for (const auto & row : t.s_min) {
    out << "    {";
    appendList(out, row, "%.4ff");
    out << "},\n";
  }
  out << "};\n";
  return out.str();
}

}  // namespace rosey_traction
