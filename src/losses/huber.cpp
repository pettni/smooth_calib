// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/losses/huber.hpp"

#include <cmath>

namespace smooth::calib {

HuberLoss::HuberLoss(double scaling) : Loss(scaling) {}

std::array<double, 3> HuberLoss::eval(const double x) const
{
  if (x <= 1) {
    return {
      x,
      1.,
      0.,
    };
  }

  const double sqrt_x = std::sqrt(x);
  return {
    2. * sqrt_x - 1.,
    1. / sqrt_x,
    -0.5 / (x * sqrt_x),
  };
}

}  // namespace smooth::calib
