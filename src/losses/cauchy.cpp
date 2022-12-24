// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/losses/cauchy.hpp"

#include <cmath>

#include "smooth/calib/math/utils.hpp"

namespace smooth::calib {

CauchyLoss::CauchyLoss(double scaling) : Loss(scaling) {}

std::array<double, 3> CauchyLoss::eval(const double x) const
{
  return {
    std::log(1. + x),
    1. / (1. + x),
    -1. / fpow<2>(1. + x),
  };
}

}  // namespace smooth::calib
