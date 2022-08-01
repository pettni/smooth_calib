// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "loss.hpp"

namespace smooth::calib {

/**
 * @brief Huber loss
 *
 * Defined as
 * \f[
 *  \rho(x) = \begin{cases}
 *    x                 & x \leq 1.
 *    2 \sqrt(x) - 1    & x > 1.
 * \f]
 */
class HuberLoss : public Loss
{
public:
  double operator()(const double x) override;
  std::pair<double, double> derivatives(const double x) override;
};

}  // namespace smooth::calib
