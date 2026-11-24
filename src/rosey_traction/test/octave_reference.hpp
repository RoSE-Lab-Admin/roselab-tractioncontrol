// The parameters of docs/traction/reference/rosey_terramechanics_octave.m and make_golden.m,
// written out field by field. The golden tests use these, not the Params() defaults, so a change
// of defaults or presets (for example the URDF wheel radius 0.150 m) cannot move them.

#ifndef ROSEY_TRACTION__TEST__OCTAVE_REFERENCE_HPP_
#define ROSEY_TRACTION__TEST__OCTAVE_REFERENCE_HPP_

#include "rosey_traction/terramechanics.hpp"

namespace test_ref
{

inline rosey_traction::Params octaveParams()
{
  rosey_traction::Params p;
  p.r = 0.1515;
  p.b = 0.05158;
  p.h = 0.013;
  p.lambda_s = 0.5;
  p.n_grousers = 18;
  p.kc = 15.6;
  p.kphi = 2407.4;
  p.n0 = 0.81;
  p.n1 = 1.16;
  p.c = 250.0;
  p.phi = 31.9 * rosey_traction::kDegToRad;
  p.K = 0.011;
  p.c1 = 0.5;
  p.c2 = -0.3;
  p.c3 = 0.0;
  p.pressure_form = rosey_traction::PressureForm::kBekker;
  p.kappa = 0.0;
  p.rho = 0.0;
  p.use_theta_prime = true;
  p.grouser_passive = rosey_traction::GrouserPassive::kOff;
  p.gravity = 9.81;
  p.n_int = 60;
  p.thf_max = 80.0 * rosey_traction::kDegToRad;
  return p;
}

// Octave vehicle: 16.01 kg, g 9.81, equal split (COM centered between the axles).
constexpr double kMassKg = 16.01;
constexpr double kGravity = 9.81;
constexpr double kWheelbase = 0.3762;
constexpr double kComFromRear = 0.1881;

}  // namespace test_ref

#endif  // ROSEY_TRACTION__TEST__OCTAVE_REFERENCE_HPP_
