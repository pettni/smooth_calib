// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "loss.hpp"

namespace smooth::calib {

/**
 * @brief Normal square loss.
 */
class SquareLoss : public Loss
{
public:
  double operator()(const double x) override;
  std::pair<double, double> derivatives(const double x) override;
};

}  // namespace smooth::calib
