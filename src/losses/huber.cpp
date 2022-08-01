// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/losses/huber.hpp"

#include <cmath>
#include <iostream>

namespace smooth::calib {

double HuberLoss::operator()(const double x)
{
  if (x <= 1) { return x; }

  return 2. * std::sqrt(x) - 1.;
}

std::pair<double, double> HuberLoss::derivatives(const double x)
{
  if (x <= 1) { return {1., 0.}; }

  const double sqrt_x = std::sqrt(x);
  return {1. / sqrt_x, -0.5 / (x * sqrt_x)};
}

}  // namespace smooth::calib
