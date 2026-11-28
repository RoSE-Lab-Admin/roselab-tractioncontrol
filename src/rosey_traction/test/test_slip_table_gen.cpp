// software_slip_table_gen: the C++ generator reproduces slip_table.h (ding_wh2) byte for byte,
// and the MLSS tables (grouser force off) match the ones the Octave functions give (Reece form added
// to normalStress).

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <iterator>
#include <string>

#include "rosey_traction/slip_table_gen.hpp"

#include "octave_reference.hpp"

namespace
{

std::string readFile(const std::string & path)
{
  std::ifstream f(path);
  EXPECT_TRUE(f.good()) << path;
  return std::string(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
}

// Everything after the first line.
std::string body(const std::string & s) {return s.substr(s.find('\n') + 1);}

}  // namespace

TEST(SlipTableGen, ReproducesSlipTableH)
{
  const auto t = rosey_traction::generateSlipTable(test_ref::octaveParams());
  const auto text = rosey_traction::formatSlipTableHeader(t, rosey_traction::kOctaveHeaderLine);
  EXPECT_EQ(text, readFile(std::string(INCLUDE_DIR) + "/rosey_traction/slip_table.h"));
}

TEST(SlipTableGen, MlssMatchesOctave)
{
  rosey_traction::Params p = *rosey_traction::soilSet("mlss_hopkins");
  p.grouser_passive = rosey_traction::GrouserPassive::kOff;   // the Octave model has no F_passive
  auto text = rosey_traction::formatSlipTableHeader(
    rosey_traction::generateSlipTable(p), rosey_traction::kOctaveHeaderLine);
  EXPECT_EQ(body(text), body(readFile(std::string(TABLES_DIR) + "/slip_table_mlss_hopkins.h")));
  p.use_theta_prime = false;
  text = rosey_traction::formatSlipTableHeader(
    rosey_traction::generateSlipTable(p), rosey_traction::kOctaveHeaderLine);
  EXPECT_EQ(
    body(text),
    body(readFile(std::string(TABLES_DIR) + "/slip_table_mlss_hopkins_no_theta_prime.h")));
}

TEST(SlipTableGen, InfeasibleWrittenAsMinusOne)
{
  rosey_traction::SlipTable t;
  t.loads_n = {20.0};
  t.alphas_deg = {0.0, 20.0};
  t.s_max = {0.44};
  t.s_min = {{0.0, std::nan("")}};
  const auto text = rosey_traction::formatSlipTableHeader(t, "// x");
  EXPECT_NE(text.find("    {0.0000f, -1.0000f},\n"), std::string::npos) << text;
}
