#include "rosey_traction/slip_table_lookup.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "rosey_traction/slip_table_gen.hpp"

// Generated table, global namespace constexpr arrays. Included only in this file.
#include "rosey_traction/slip_table.h"

namespace rosey_traction
{

namespace
{

struct Bracket
{
  int i0;
  double t;   // weight of index i0 + 1, in [0, 1]
};

// Locate x on an ascending grid. x must already be inside [g[0], g[n-1]].
Bracket locate(const std::vector<float> & grid, double x)
{
  const int n = static_cast<int>(grid.size());
  int i = 0;
  while (i < n - 2 && x > static_cast<double>(grid[i + 1])) {
    ++i;
  }
  if (n == 1) {return {0, 0.0};}
  const double g0 = grid[i];
  const double g1 = grid[i + 1];
  double t = (x - g0) / (g1 - g0);
  t = std::clamp(t, 0.0, 1.0);
  return {i, t};
}

// A value as the header writes it ("%.4f" then read back as a float literal); NaN -> -1.
float asWritten(double v, const char * fmt)
{
  if (std::isnan(v)) {return -1.0f;}
  char buf[64];
  std::snprintf(buf, sizeof(buf), fmt, v);
  return std::strtof(buf, nullptr);
}

std::vector<float> asWritten(const std::vector<double> & v, const char * fmt)
{
  std::vector<float> out;
  for (double x : v) {out.push_back(asWritten(x, fmt));}
  return out;
}

}  // namespace

SlipLimits::SlipLimits(const SlipTable & table)
: loads_(asWritten(table.loads_n, "%.2f")),
  alphas_(asWritten(table.alphas_deg, "%.2f")),
  s_max_(asWritten(table.s_max, "%.4f"))
{
  for (const auto & row : table.s_min) {
    for (double v : row) {s_min_.push_back(asWritten(v, "%.4f"));}
  }
}

const SlipLimits & SlipLimits::compiled()
{
  static const SlipLimits table = [] {
      SlipLimits t;
      t.loads_.assign(LOAD_GRID_N, LOAD_GRID_N + N_LOAD);
      t.alphas_.assign(ALPHA_GRID_DEG, ALPHA_GRID_DEG + N_ALPHA);
      t.s_max_.assign(S_MAX, S_MAX + N_LOAD);
      for (int i = 0; i < N_LOAD; ++i) {
        t.s_min_.insert(t.s_min_.end(), S_MIN[i], S_MIN[i] + N_ALPHA);
      }
      return t;
    }();
  return table;
}

double SlipLimits::sMax(double w) const
{
  if (!std::isfinite(w) || loads_.empty()) {
    return kInfeasible;
  }
  const Bracket b = locate(loads_, std::clamp(w, double{loads_.front()}, double{loads_.back()}));
  const double v0 = s_max_[b.i0];
  if (b.t == 0.0) {return v0;}
  const double v1 = s_max_[b.i0 + 1];
  if (b.t == 1.0) {return v1;}
  return (1.0 - b.t) * v0 + b.t * v1;
}

double SlipLimits::sMin(double w, double alpha_deg) const
{
  if (!std::isfinite(w) || !std::isfinite(alpha_deg) || loads_.empty() || alphas_.empty()) {
    return kInfeasible;
  }
  if (alpha_deg > static_cast<double>(alphas_.back())) {
    return kInfeasible;
  }
  const double w_c = std::clamp(w, double{loads_.front()}, double{loads_.back()});
  const double a_c = std::max(alpha_deg, double{alphas_.front()});

  const Bracket bw = locate(loads_, w_c);
  const Bracket ba = locate(alphas_, a_c);

  double sum = 0.0;
  for (int di = 0; di <= 1; ++di) {
    for (int dj = 0; dj <= 1; ++dj) {
      const double weight = (di ? bw.t : 1.0 - bw.t) * (dj ? ba.t : 1.0 - ba.t);
      if (weight == 0.0) {
        continue;
      }
      const double v = sMinAt(bw.i0 + di, ba.i0 + dj);
      if (v < 0.0) {
        return kInfeasible;
      }
      sum += weight * v;
    }
  }
  return sum;
}

double sMax(double w) {return SlipLimits::compiled().sMax(w);}
double sMin(double w, double alpha_deg) {return SlipLimits::compiled().sMin(w, alpha_deg);}
int tableLoadCount() {return SlipLimits::compiled().loadCount();}
int tableAlphaCount() {return SlipLimits::compiled().alphaCount();}
double tableLoad(int i) {return SlipLimits::compiled().load(i);}
double tableAlpha(int j) {return SlipLimits::compiled().alpha(j);}
double tableSMax(int i) {return SlipLimits::compiled().sMaxAt(i);}
double tableSMin(int i, int j) {return SlipLimits::compiled().sMinAt(i, j);}

}  // namespace rosey_traction
