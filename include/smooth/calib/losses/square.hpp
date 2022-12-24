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
  SquareLoss(double scaling = 1.);

protected:
  std::array<double, 3> eval(const double x) const override;
};

}  // namespace smooth::calib
