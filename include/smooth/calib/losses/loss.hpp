// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <utility>

namespace smooth::calib {

/**
 * @brief A loss function \f$\rho\f$ defines a loss
 * \f[
 *   l(x) = \frac{1}{2} \rho \left( r(x)^T r(x) \right)
 * \f]
 * where \f$ r(x) \f$ is a Residual.
 *
 * Losses must satisfy the following conditions:
 *  - \f$ \rho(0)  = 0  \f$
 *  - \f$ \rho'(0) = 1 \f$
 *  - \f$ \rho'(x) > 0 \f$
 */
class Loss
{
public:
  /**
   * @brief Destructor.
   */
  virtual ~Loss();

  /**
   * @brief Evaluate loss function.
   * @param x value of squared residual.
   * @return value of rho(x)
   */
  virtual double operator()(const double x) = 0;

  /**
   * @brief Evaluate loss function derivatives.
   * @param x value of squared residual.
   * @return {drho/dx, d2rho/dx2}
   */
  virtual std::pair<double, double> derivatives(const double x) = 0;
};

};  // namespace smooth::calib
