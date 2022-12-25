// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/losses/soft_l1.hpp"

#include <cmath>

#include "smooth/calib/math/utils.hpp"

namespace smooth::calib {

SoftL1Loss::SoftL1Loss(double scaling) : Loss(scaling) {}

std::array<double, 3> SoftL1Loss::eval(const double x) const
{
  const double sq = std::sqrt(1. + x);
  return {
    2. * (sq - 1.),
    1. / sq,
    -0.5 / fpow<3>(sq),
  };
}

}  // namespace smooth::calib
