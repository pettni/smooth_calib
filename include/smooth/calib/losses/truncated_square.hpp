// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "loss.hpp"

namespace smooth::calib {

/**
 * @brief Truncated square loss.
 *
 * Defined as
 * \f[
 *  \rho(x) =
 *    \begin{cases}
 *      x    & x \leq 1.
 *      1    & x > 1.
 *    \end{cases}
 * \f]
 */
class TruncatedSquareLoss : public Loss
{
public:
  TruncatedSquareLoss(double scaling = 1.);

protected:
  std::array<double, 3> eval(const double x) const override;
};

}  // namespace smooth::calib
