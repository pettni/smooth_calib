// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/losses/truncated_square.hpp"

namespace smooth::calib {

TruncatedSquareLoss::TruncatedSquareLoss(double scaling) : Loss(scaling) {}

std::array<double, 3> TruncatedSquareLoss::eval(const double x) const
{
  if (x <= 1) {
    return {
      x,
      1.,
      0.,
    };
  }

  return {
    1.,
    0.,
    0.,
  };
}

}  // namespace smooth::calib
