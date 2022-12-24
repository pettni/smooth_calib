// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "loss.hpp"

namespace smooth::calib {

/**
 * @brief German-McClure loss.
 *
 * Defined as
 * \f[
 *  \rho(x) = \frac{x}{1+x}
 * \f]
 */
class GermanMcClureLoss : public Loss
{
public:
  GermanMcClureLoss(double scaling = 1.);

protected:
  std::array<double, 3> eval(const double x) const override;
};

}  // namespace smooth::calib
