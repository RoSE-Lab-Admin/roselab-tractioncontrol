// Compares the C++ port against golden values from docs/traction/reference/make_golden.m.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "csv.hpp"
#include "octave_reference.hpp"
#include "rosey_traction/terramechanics.hpp"

using rosey_traction::Params;

namespace
{

Params roseyParams() {return test_ref::octaveParams();}

// Ding Wh2 wheel as in make_golden.m (h = 15 mm), same soil.
Params dingParams()
{
  Params p = test_ref::octaveParams();
  p.r = 0.15735;
  p.b = 0.165;
  p.h = 0.015;
  return p;
}

Params paramsFor(const std::string & wheel)
{
  return wheel == "rosey" ? roseyParams() : dingParams();
}

// 0.5% relative, or 1e-3 absolute when the golden value is small.
::testing::AssertionResult closeTo(double actual, double expected, const char * what)
{
  const double tol = (std::abs(expected) < 0.2) ? 1e-3 : 0.005 * std::abs(expected);
  if (std::abs(actual - expected) <= tol) {
    return ::testing::AssertionSuccess();
  }
  return ::testing::AssertionFailure() << what << ": got " << actual << ", expected " << expected
                                       << " (tol " << tol << ")";
}

}  // namespace

TEST(Terramechanics, DefaultParamsMatchOctave)
{
  const Params p;
  EXPECT_TRUE(p.validate().empty()) << p.validate();
  EXPECT_DOUBLE_EQ(p.rs(), 0.1515 + 0.5 * 0.013);
  EXPECT_DOUBLE_EQ(p.Rj(), 0.1515 + 0.013);
}

TEST(Terramechanics, ValidateRejectsOddIntervals)
{
  Params p;
  p.n_int = 61;
  EXPECT_FALSE(p.validate().empty());
}

TEST(Terramechanics, SimpsonIsExactForCubic)
{
  // Simpson is exact for polynomials up to degree 3.
  const int n = 10;
  std::vector<double> f(n + 1);
  for (int i = 0; i <= n; ++i) {
    const double x = 2.0 * i / n;
    f[i] = x * x * x - x + 1.0;
  }
  EXPECT_NEAR(rosey_traction::simpson(f, 0.0, 2.0), 4.0 - 2.0 + 2.0, 1e-12);
  EXPECT_EQ(rosey_traction::simpson(std::vector<double>{1.0, 2.0}, 0.0, 1.0), 0.0);
}

TEST(Terramechanics, GoldenForces)
{
  const auto rows = test_csv::read(std::string(TEST_DATA_DIR) + "/golden_forces.csv");
  ASSERT_EQ(rows.size(), 40u);
  for (const auto & row : rows) {
    const Params p = paramsFor(row.str("wheel"));
    const auto f = rosey_traction::wheelForces(row.num("thf_rad"), row.num("s"), p);
    SCOPED_TRACE(row.str("wheel") + " thf=" + row.str("thf_rad") + " s=" + row.str("s"));
    EXPECT_TRUE(closeTo(f.W, row.num("W_N"), "W"));
    EXPECT_TRUE(closeTo(f.DP, row.num("DP_N"), "DP"));
    EXPECT_TRUE(closeTo(f.T, row.num("T_Nm"), "T"));
    EXPECT_TRUE(closeTo(f.FT, row.num("FT_N"), "FT"));
    EXPECT_TRUE(closeTo(f.R, row.num("R_N"), "R"));
  }
}

TEST(Terramechanics, GoldenCurves)
{
  const auto rows = test_csv::read(std::string(TEST_DATA_DIR) + "/golden_curves.csv");
  ASSERT_EQ(rows.size(), 52u);
  for (const auto & row : rows) {
    const Params p = paramsFor(row.str("wheel"));
    const double s = row.num("s");
    SCOPED_TRACE(row.str("wheel") + " W=" + row.str("W_target_N") + " s=" + row.str("s"));
    const auto thf = rosey_traction::solveEntryAngle(row.num("W_target_N"), s, p);
    ASSERT_TRUE(thf.has_value());
    EXPECT_NEAR(*thf, row.num("thf_rad"), 1e-4);
    EXPECT_TRUE(closeTo(p.r * (1.0 - std::cos(*thf)), row.num("z_m"), "z"));
    const auto f = rosey_traction::wheelForces(*thf, s, p);
    EXPECT_TRUE(closeTo(f.DP, row.num("DP_N"), "DP"));
    EXPECT_TRUE(closeTo(f.T, row.num("T_Nm"), "T"));
  }
}

TEST(Terramechanics, EntryAngleOutOfRange)
{
  const Params p;
  EXPECT_FALSE(rosey_traction::solveEntryAngle(1e6, 0.1, p).has_value());
  EXPECT_FALSE(rosey_traction::solveEntryAngle(std::nan(""), 0.1, p).has_value());
  EXPECT_FALSE(rosey_traction::torqueAt(1e6, 0.1, p).has_value());
}

// Phase 5b Step 7: Wong-Reece pressure form, use_theta_prime switch, named soil sets.

TEST(Terramechanics, BekkerAndReeceAgreeAtFixedN)
{
  // With n1 = 0 the exponent N = n0 for every slip, so kappa = (kc/b + kphi)*1e3*b^N makes the
  // two forms identical.
  Params bekker;
  bekker.n1 = 0.0;
  Params reece = bekker;
  reece.pressure_form = rosey_traction::PressureForm::kReece;
  reece.kappa = (bekker.kc / bekker.b + bekker.kphi) * 1e3 * std::pow(bekker.b, bekker.n0);
  ASSERT_TRUE(reece.validate().empty()) << reece.validate();
  for (double thf_deg : {10.0, 20.0, 35.0, 60.0}) {
    for (double s : {0.0, 0.1, 0.3, 0.6, 0.9}) {
      const double thf = thf_deg * rosey_traction::kDegToRad;
      const auto a = rosey_traction::wheelForces(thf, s, bekker);
      const auto b = rosey_traction::wheelForces(thf, s, reece);
      SCOPED_TRACE("thf=" + std::to_string(thf_deg) + " s=" + std::to_string(s));
      EXPECT_NEAR(b.W, a.W, 1e-9 * std::abs(a.W));
      EXPECT_NEAR(b.DP, a.DP, 1e-9 * std::max(std::abs(a.DP), 1.0));
      EXPECT_NEAR(b.T, a.T, 1e-9 * std::abs(a.T));
      EXPECT_NEAR(b.R, a.R, 1e-9 * std::abs(a.R));
    }
  }
}

TEST(Terramechanics, ValidateRejectsReeceWithoutKappa)
{
  Params p;
  p.pressure_form = rosey_traction::PressureForm::kReece;
  EXPECT_FALSE(p.validate().empty());
  p.kappa = 26278.0;
  EXPECT_TRUE(p.validate().empty());
}

TEST(Terramechanics, SoilSets)
{
  const auto ding = rosey_traction::soilSet("ding_wh2");
  ASSERT_TRUE(ding.has_value());
  EXPECT_EQ(ding->pressure_form, rosey_traction::PressureForm::kBekker);
  EXPECT_DOUBLE_EQ(ding->kc, Params().kc);
  EXPECT_DOUBLE_EQ(ding->K, Params().K);
  EXPECT_TRUE(ding->use_theta_prime);

  const auto m = rosey_traction::soilSet("mlss_hopkins");
  ASSERT_TRUE(m.has_value());
  EXPECT_TRUE(m->validate().empty()) << m->validate();
  EXPECT_EQ(m->pressure_form, rosey_traction::PressureForm::kReece);
  EXPECT_DOUBLE_EQ(m->kappa, 26278.0);
  EXPECT_DOUBLE_EQ(m->n0, 0.874);
  EXPECT_DOUBLE_EQ(m->n1, 0.590);
  EXPECT_DOUBLE_EQ(m->c, 179.9);
  EXPECT_DOUBLE_EQ(m->phi, 35.6 * rosey_traction::kDegToRad);
  EXPECT_DOUBLE_EQ(m->K, 0.0328);
  EXPECT_DOUBLE_EQ(m->c1, 0.336);
  EXPECT_DOUBLE_EQ(m->c2, 0.247);
  EXPECT_DOUBLE_EQ(m->c3, 0.0);
  EXPECT_DOUBLE_EQ(m->rho, 1801.0);
  EXPECT_EQ(m->grouser_passive, rosey_traction::GrouserPassive::kDrawbarAndTorque);
  EXPECT_EQ(ding->grouser_passive, rosey_traction::GrouserPassive::kOff);
  EXPECT_DOUBLE_EQ(m->b, 0.05158);
  EXPECT_DOUBLE_EQ(m->r, Params().r);

  EXPECT_FALSE(rosey_traction::soilSet("mlss").has_value());
}

TEST(Terramechanics, MlssHopkinsFiniteOverOperatingRange)
{
  const Params p = *rosey_traction::soilSet("mlss_hopkins");
  for (double w = 20.0; w <= 60.0 + 1e-9; w += 5.0) {
    for (int k = 0; k <= 12; ++k) {
      const double s = 0.05 * k;
      SCOPED_TRACE("W=" + std::to_string(w) + " s=" + std::to_string(s));
      const auto thf = rosey_traction::solveEntryAngle(w, s, p);
      ASSERT_TRUE(thf.has_value());
      const auto f = rosey_traction::wheelForces(*thf, s, p);
      EXPECT_TRUE(std::isfinite(f.W) && std::isfinite(f.DP) && std::isfinite(f.T));
      EXPECT_NEAR(f.W, w, 1e-6 * w);
      EXPECT_GT(f.T, 0.0);
    }
  }
}

// Reference points: Octave (rosey_terramechanics_octave.m functions with kEq = kappa*(r/b)^N for
// the Reece form), checked by hand in Python.

TEST(Terramechanics, ReeceNormalStressPoint)
{
  // theta 10 deg, theta_f 25 deg, s 0.2: N = 0.874 + 0.59*0.2 = 0.992,
  // theta_m = (0.336 + 0.247*0.2)*25 = 9.64 deg, so 10 deg is on the front arc:
  // sigma = 26278 * (0.1515/0.05158)^0.992 * (cos 10 - cos 25)^0.992.
  const Params p = *rosey_traction::soilSet("mlss_hopkins");
  const double d = rosey_traction::kDegToRad;
  EXPECT_NEAR(rosey_traction::normalStress(10.0 * d, 25.0 * d, 0.2, p), 6130.42615921, 1e-6);
  EXPECT_NEAR(rosey_traction::normalStress(3.0 * d, 25.0 * d, 0.2, p), 2524.0165422, 1e-6);
}

TEST(Terramechanics, NoThetaPrimeShearPoint)
{
  // Ding soil, theta 10 deg, theta_f 25 deg, s 0.2, sigma 5000 Pa, shear from theta_f:
  // j = r_s*((thf - th) - (1 - s)*(sin thf - sin th)), tau = (c + sigma tan phi)(1 - exp(-j/K)).
  Params p;
  p.use_theta_prime = false;
  const double d = rosey_traction::kDegToRad;
  EXPECT_NEAR(
    rosey_traction::shearStress(10.0 * d, 25.0 * d, 0.2, 5000.0, p), 1994.56128966, 1e-6);
  // The lug tips (radius r + h) enter the soil before the rim, theta_f' > theta_f, so with
  // theta_f' the shear starts earlier and the displacement and stress are larger.
  p.use_theta_prime = true;
  EXPECT_GT(rosey_traction::shearStress(10.0 * d, 25.0 * d, 0.2, 5000.0, p), 1995.0);
}

TEST(Terramechanics, MlssForcesMatchOctave)
{
  Params p = *rosey_traction::soilSet("mlss_hopkins");
  p.grouser_passive = rosey_traction::GrouserPassive::kOff;   // the Octave model has no F_passive
  const double thf = 25.0 * rosey_traction::kDegToRad;
  auto f = rosey_traction::wheelForces(thf, 0.2, p);
  EXPECT_NEAR(f.W, 12.536261227, 1e-8);
  EXPECT_NEAR(f.DP, 1.14892575671, 1e-8);
  EXPECT_NEAR(f.T, 0.580893685196, 1e-9);
  p.use_theta_prime = false;
  f = rosey_traction::wheelForces(thf, 0.2, p);
  EXPECT_NEAR(f.W, 12.2308249687, 1e-8);
  EXPECT_NEAR(f.DP, -0.252099706699, 1e-8);
  EXPECT_NEAR(f.T, 0.353250931062, 1e-9);
}

// Grouser passive force (Hopkins Eq. 3.4).

TEST(Terramechanics, GrouserPassiveForcePoint)
{
  // MLSS, theta_f 25 deg: z = r(1 - cos thf) = 14.19 mm, N_active = thf*18/(2 pi) = 1.25,
  // phi_mod = atan(2/3 tan 35.6) = 25.51 deg, Nq = 13.464, Nc = 26.115,
  // F = 1.25 * b * h * (2/3*179.9*Nc + 1801*9.81*0.6*z*Nq). Computed by hand in Python.
  const Params p = *rosey_traction::soilSet("mlss_hopkins");
  EXPECT_NEAR(rosey_traction::grouserPassiveForce(25.0 * rosey_traction::kDegToRad, p),
    4.32329798951, 1e-9);
}

TEST(Terramechanics, GrouserPassiveOptions)
{
  Params off = *rosey_traction::soilSet("mlss_hopkins");
  off.grouser_passive = rosey_traction::GrouserPassive::kOff;
  Params dp = off;
  dp.grouser_passive = rosey_traction::GrouserPassive::kDrawbar;
  Params both = off;
  both.grouser_passive = rosey_traction::GrouserPassive::kDrawbarAndTorque;
  const double thf = 25.0 * rosey_traction::kDegToRad;
  const auto f0 = rosey_traction::wheelForces(thf, 0.2, off);
  const auto f1 = rosey_traction::wheelForces(thf, 0.2, dp);
  const auto f2 = rosey_traction::wheelForces(thf, 0.2, both);
  const double fp = 4.32329798951;
  EXPECT_EQ(f0.F_passive, 0.0);
  EXPECT_NEAR(f1.F_passive, fp, 1e-9);
  EXPECT_NEAR(f1.DP, f0.DP + fp, 1e-9);
  EXPECT_DOUBLE_EQ(f1.T, f0.T);
  EXPECT_NEAR(f2.DP, f0.DP + fp, 1e-9);
  EXPECT_NEAR(f2.T, f0.T + fp * (0.1515 + 0.013 / 2.0), 1e-9);
  for (const auto & f : {f1, f2}) {   // vertical load and gross tractive force unchanged
    EXPECT_DOUBLE_EQ(f.W, f0.W);
    EXPECT_DOUBLE_EQ(f.FT, f0.FT);
  }
  // Needs a density: ding_wh2 has none.
  Params ding = test_ref::octaveParams();
  ding.grouser_passive = rosey_traction::GrouserPassive::kDrawbar;
  EXPECT_FALSE(ding.validate().empty());
}
