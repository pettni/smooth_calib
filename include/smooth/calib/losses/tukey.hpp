// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "loss.hpp"

namespace smooth::calib {

/**
 * @brief Tukey loss.
 *
 * Defined as
 * \f[
 *  \rho(x) =
 *    \begin{cases}
 *      (1 / 3) (1 - (1 - x)^3)    & x \leq 1.
 *      1 / 3                      & x > 1.
 *    \end{cases}
 * \f]
 */
class TukeyLoss : public Loss
{
public:
  TukeyLoss(double scaling = 1.);

protected:
  std::array<double, 3> eval(const double x) const override;
};

}  // namespace smooth::calib
