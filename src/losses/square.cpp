// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/losses/square.hpp"

namespace smooth::calib {

double SquareLoss::operator()(double x) { return x; }

std::pair<double, double> SquareLoss::derivatives(double) { return {1., 0.}; }

}  // namespace smooth::calib
