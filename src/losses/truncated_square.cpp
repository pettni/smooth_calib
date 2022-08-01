// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/losses/truncated_square.hpp"

namespace smooth::calib {

double TruncatedSquareLoss::operator()(const double x)
{
  if (x <= 1) { return x; }

  return 1.;
}

std::pair<double, double> TruncatedSquareLoss::derivatives(const double x)
{
  if (x <= 1) { return {1., 0.}; }

  return {0., 0.};
}

}  // namespace smooth::calib
