// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/losses/tukey.hpp"

#include "smooth/calib/math/utils.hpp"

namespace smooth::calib {

TukeyLoss::TukeyLoss(double scaling) : Loss(scaling) {}

std::array<double, 3> TukeyLoss::eval(const double x) const
{
  if (x <= 1) {
    return {
      (1. - fpow<3>(1. - x)) / 3.,
      fpow<2>(1. - x),
      -2. * (1. - x),
    };
  }

  return {
    1.,
    0.,
    0.,
  };
}

}  // namespace smooth::calib
