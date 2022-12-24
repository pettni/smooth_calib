// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/losses/square.hpp"

namespace smooth::calib {

SquareLoss::SquareLoss(double scaling) : Loss(scaling) {}

std::array<double, 3> SquareLoss::eval(const double x) const
{
  return {
    x,
    1.,
    0.,
  };
}

}  // namespace smooth::calib
