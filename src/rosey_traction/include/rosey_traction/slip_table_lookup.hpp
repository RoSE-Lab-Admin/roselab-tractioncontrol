// Lookup of the slip limits S_MAX(W) and S_MIN(W, alpha).
//
// SlipLimits holds one table. TractionCore builds its own at startup from the configured model
// and vehicle (generateSlipTable), so the limits always match the soil set, wheel radius and
// mass in use. Values are stored exactly as the generated header writes them (4 decimals, as
// float), so a run-time table for ding_wh2 with the Octave parameters equals slip_table.h.
// SlipLimits::compiled() is the table in slip_table.h; the free functions sMax and sMin use it.
//
// sMax(W):       linear interpolation of S_MAX over wheel load. Loads outside the grid are
//                clamped to the nearest grid end.
// sMin(W, alpha): bilinear interpolation of S_MIN over load and incline [deg].
//                Load is clamped to the grid. Incline below 0 (downhill) is clamped to 0.
//                Incline above the last grid value (20 deg) returns kInfeasible: the table
//                says nothing there and clamping would understate the required slip.
//                A cell is infeasible if any corner that carries non-zero weight is -1.
//                Corners with zero weight are ignored, so exact grid points always return
//                their own table value.

#ifndef ROSEY_TRACTION__SLIP_TABLE_LOOKUP_HPP_
#define ROSEY_TRACTION__SLIP_TABLE_LOOKUP_HPP_

#include <vector>

namespace rosey_traction
{

struct SlipTable;

constexpr double kInfeasible = -1.0;

class SlipLimits
{
public:
  // From a generated table: values rounded as formatSlipTableHeader writes them, NaN -> -1.
  explicit SlipLimits(const SlipTable & table);

  // The table compiled in from slip_table.h.
  static const SlipLimits & compiled();

  double sMax(double w) const;
  double sMin(double w, double alpha_deg) const;

  int loadCount() const {return static_cast<int>(loads_.size());}
  int alphaCount() const {return static_cast<int>(alphas_.size());}
  double load(int i) const {return loads_[i];}
  double alpha(int j) const {return alphas_[j];}
  double sMaxAt(int i) const {return s_max_[i];}
  double sMinAt(int i, int j) const {return s_min_[i * alphas_.size() + j];}

private:
  SlipLimits() = default;

  std::vector<float> loads_, alphas_, s_max_, s_min_;   // s_min_ row-major [load][incline]
};

// The compiled table (slip_table.h).
double sMax(double w);
double sMin(double w, double alpha_deg);
int tableLoadCount();
int tableAlphaCount();
double tableLoad(int i);
double tableAlpha(int j);
double tableSMax(int i);
double tableSMin(int i, int j);

}  // namespace rosey_traction

#endif  // ROSEY_TRACTION__SLIP_TABLE_LOOKUP_HPP_
