// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/losses/german_mcclure.hpp"

#include <cmath>

#include "smooth/calib/math/utils.hpp"

namespace smooth::calib {

GermanMcClureLoss::GermanMcClureLoss(double scaling) : Loss(scaling) {}

std::array<double, 3> GermanMcClureLoss::eval(const double x) const
{
  return {
    x / (1. + x),
    1. / fpow<2>(1. + x),
    -2. / fpow<3>(1. + x),
  };
}

}  // namespace smooth::calib
