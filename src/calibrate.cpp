#include "smooth/calib/calibrate.hpp"

#include <unordered_map>

namespace smooth::calib {

struct VariableInfo
{
  enum class Parameterization { SE3, Rn } parameterization;

  int dof;
};

void calibrate(const std::vector<std::unique_ptr<Sample>> & samples)
{
  // INTRODUCE ALL BLOCKS

  std::unordered_map<std::string, VariableInfo> vars;

  // spline basis

  // intrinsics

  // additional variables

  // SET UP OPTIMIZATION PROBLEM (f, df)

  // solve optimization problem
}

}  // namespace smooth::calib
