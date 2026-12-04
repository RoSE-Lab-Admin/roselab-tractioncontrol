// Terramechanics wheel model for RoSEy traction control.
//
// Port of docs/traction/reference/rosey_terramechanics_octave.m (functions section).
// Model: Ding et al. 2009 (IROS), Eqs. 16 to 22.
//   Normal stress: Bekker pressure-sinkage with Wong-Reece stress distribution (default), or
//                  the Wong-Reece pressure form used by Hopkins (dissertation Eq. 3.6).
//   Shear stress:  Janosi-Hanamoto, shearing radius r_s = r + lambda_s*h.
//   Grousers:      lug-entry angle theta_f' (Ding Eq. 17) in the shear displacement (default),
//                  or shear starting at theta_f as in Hopkins Eq. 3.13 (use_theta_prime false).
//
//   Grouser passive force (option, default off): Hopkins Eq. 3.4, Terzaghi local shear,
//                  F_passive = N_active * b * h * (c_mod*Nc + rho*g*z_avg*Nq),
//                  N_active = theta_f * n_grousers / (2 pi), z_avg = 0.6 z, c_mod = 2/3 c,
//                  phi_mod = atan(2/3 tan phi), Nq and Nc from Hopkins Eq. 6.27 at phi_mod.
//                  kDrawbar adds it to DP (Hopkins Eq. 3.2). kDrawbarAndTorque also adds
//                  F_passive * (r + h/2) to T (Bailey: Eq. 3.3 carries the grousers only
//                  through r_s, so it under-predicts T; r + h/2 is the grouser-face centroid).
//                  F_T, and so the tractive-force knee, is the shear integral only.
//                  r_s and F_passive do not double-count (Hopkins p. 17): r_s moves the
//                  tangential shear surface to the lug tips, F_passive is the normal bearing
//                  reaction on the lug faces. z_avg = 0.6 z is a simplification, not derived
//                  (Bailey: a candidate for fitting). N_active spans 0..theta_f, not
//                  theta_r..theta_f. See docs/traction/PHASE5B_THESIS_UPDATE.md.
//   Radii:         r_s = r + lambda_s*h wherever it is the more accurate radius: shear
//                  displacement, the shear terms of W and DP, torque, and the slip ratio
//                  s = 1 - v / (r_s omega) (Hopkins Eq. 3.10). Plain r for the rim geometry:
//                  normal stress, sinkage and entry angle.
//
// The Octave script's useSlipSinkage switch is not ported: N = n0 + n1*s always.
// The defaults are the validated variant that make_golden.m uses.
//
// Units: SI (m, N, Pa, rad). kc and kphi keep the Octave units (kPa based); the 1e3 factor
// is applied inside normalStress exactly as in the script. kappa is in Pa.
//
// No ROS includes: this file must stay plain C++17.

#ifndef ROSEY_TRACTION__TERRAMECHANICS_HPP_
#define ROSEY_TRACTION__TERRAMECHANICS_HPP_

#include <optional>
#include <string>
#include <vector>

namespace rosey_traction
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;

// Pressure-sinkage form of the front-arc normal stress, sigma = k_eq * (cos th - cos thf)^N:
//   kBekker: k_eq = (kc/b + kphi) * 1e3 * r^N         (Ding 2009 Eq. 20)
//   kReece:  k_eq = kappa * (r/b)^N                   (Wong-Reece, Hopkins Eq. 3.6)
// The two agree when (kc/b + kphi) * 1e3 = kappa / b^N at the same N.
enum class PressureForm {kBekker, kReece};

enum class GrouserPassive {kOff, kDrawbar, kDrawbarAndTorque};

struct Params
{
  // Wheel
  double r = 0.1515;          // wheel radius [m]
  double b = 0.05158;         // wheel width [m]
  double h = 0.013;           // grouser height [m]
  double lambda_s = 0.5;      // lug shearing coefficient [-]
  int n_grousers = 18;        // grousers per wheel (Hopkins Section 5.3) [-]

  // Soil (Ding et al. 2011 Table 2, n0/n1/K fitted from Ding 2009 Wh2)
  double kc = 15.6;           // cohesive modulus of sinkage [kPa/m^(n-1)]
  double kphi = 2407.4;       // frictional modulus of sinkage [kPa/m^n]
  double n0 = 0.81;           // static sinkage exponent [-]
  double n1 = 1.16;           // slip-sinkage coefficient [-]
  double c = 250.0;           // cohesion [Pa]
  double phi = 31.9 * kDegToRad;  // internal friction angle [rad]
  double K = 0.011;           // shear deformation modulus [m]
  double c1 = 0.5;            // max stress angle coefficient [-]
  double c2 = -0.3;           // max stress angle slip coefficient [-]
  double c3 = 0.0;            // exit angle constant, theta_r = c3*theta_f [-]
  PressureForm pressure_form = PressureForm::kBekker;
  double kappa = 0.0;         // Wong-Reece pressure modulus [Pa], used only with kReece
  double rho = 0.0;           // soil bulk density [kg/m^3], used only by the grouser force

  // Model options
  bool use_theta_prime = true;  // false: shear displacement starts at theta_f (Hopkins Eq. 3.13)
  GrouserPassive grouser_passive = GrouserPassive::kOff;
  double gravity = 9.81;        // [m/s^2], used only by the grouser force

  // Numerics
  int n_int = 60;                     // Simpson intervals, must be even
  double thf_max = 80.0 * kDegToRad;  // upper bound for entry angle [rad]

  double rs() const {return r + lambda_s * h;}   // shearing radius [m]
  double Rj() const {return r + h;}              // lug tip radius used for theta_f' [m]

  // Empty string if the parameters are usable, otherwise a description of the problem.
  std::string validate() const;
};

struct Forces
{
  double W = 0.0;    // vertical load [N]
  double DP = 0.0;   // drawbar pull [N]
  double T = 0.0;    // driving torque [N m]
  double FT = 0.0;   // gross tractive force [N]
  double R = 0.0;    // compaction resistance [N]
  double F_passive = 0.0;  // grouser passive force [N], 0 unless grouser_passive is on
};

// Grouser passive force F_passive [N] at entry angle thf (Hopkins Eq. 3.4), whatever the
// grouser_passive setting.
double grouserPassiveForce(double thf, const Params & p);

// Sinkage exponent N = n0 + n1*s (Ding 2009 Eq. 16).
double sinkageExponent(double s, const Params & p);

// Normal stress sigma(theta) [Pa] (Ding 2009 Eq. 20).
double normalStress(double th, double thf, double s, const Params & p);

// Shear stress tau(theta) [Pa] for a given normal stress sig (Ding 2009 Eq. 21). The shear
// displacement starts at theta_f' (lug tips entering the soil) or, with use_theta_prime false,
// at theta_f.
double shearStress(double th, double thf, double s, double sig, const Params & p);

// W, DP, T, FT, R for entry angle thf and slip s (Ding 2009 Eq. 22).
// Integrates over theta in [c3*thf, thf] with composite Simpson, p.n_int intervals.
Forces wheelForces(double thf, double s, const Params & p);

// Composite Simpson's rule on evenly spaced samples f over [x0, x1].
// f.size() - 1 must be even and at least 2; returns 0 otherwise.
double simpson(const std::vector<double> & f, double x0, double x1);

// Bisection for theta_f such that W(theta_f, s) = w_target, on [1e-4, thf_max].
// Returns std::nullopt when the load is beyond the model range (W(thf_max) < w_target)
// or the target is not finite.
// tol is the bracket width at which bisection stops (make_golden.m uses 1e-10).
std::optional<double> solveEntryAngle(
  double w_target, double s, const Params & p, double tol = 1e-10);

// Torque at load w and slip s: solveEntryAngle, then wheelForces. nullopt if out of range.
std::optional<double> torqueAt(double w, double s, const Params & p, double tol = 1e-10);

// Named soil sets. Each returns Params with the RoSEy wheel and that soil:
//   "ding_wh2":     the defaults above (Ding 2011 Table 2, n0/n1/K fitted from Ding 2009 Wh2),
//                   Bekker form.
//   "mlss_hopkins": CSM-LHT-T-30 nominal set from Hopkins' dissertation Table 6.4, Wong-Reece
//                   form: kappa 26278 Pa, n0 0.874, n1 0.590, c 179.9 Pa, phi 35.6 deg,
//                   K 0.0328 m, c1 = a1 = 0.336, c2 = a2 = 0.247, c3 = 0.
//                   rho 1801 kg/m^3 (Jehn, 90% relative density), grouser passive force on
//                   (kDrawbarAndTorque): Hopkins fit these values with that force in his model.
//                   b stays 0.05158 m (Hopkins uses 0.0516).
// nullopt for an unknown name.
std::optional<Params> soilSet(const std::string & name);
std::vector<std::string> soilSetNames();

}  // namespace rosey_traction

#endif  // ROSEY_TRACTION__TERRAMECHANICS_HPP_
