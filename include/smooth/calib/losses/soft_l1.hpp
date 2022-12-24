// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "loss.hpp"

namespace smooth::calib {

/**
 * @brief Soft L1 loss.
 *
 * Defined as
 * \f[
 *  \rho(x) = 2 (\sqrt(1 + x) - 1)
 * \f]
 */
class SoftL1Loss : public Loss
{
public:
  SoftL1Loss(double scaling = 1.);

protected:
  std::array<double, 3> eval(const double x) const override;
};

}  // namespace smooth::calib
