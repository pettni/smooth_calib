// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "loss.hpp"

namespace smooth::calib {

/**
 * @brief Cauchy loss.
 *
 * Defined as
 * \f[
 *  \rho(x) = \log(1 + x)
 * \f]
 */
class CauchyLoss : public Loss
{
public:
  CauchyLoss(double scaling = 1.);

protected:
  std::array<double, 3> eval(const double x) const override;
};

}  // namespace smooth::calib
