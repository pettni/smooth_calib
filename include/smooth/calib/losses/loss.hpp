// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <array>
#include <utility>

namespace smooth::calib {

/**
 * @brief A loss function \f$ \rho \f$ defines a loss
 * \f[
 *   l(x) = \frac{k^2}{2} \rho \left( \frac{\|r(x)\|^2}{k^2} \right)
 * \f]
 * where \f$ r(x) \f$ is a Residual and \f$ k \f$ is the scaling.
 *
 * Losses must satisfy the following conditions:
 *  - \f$ \rho(0)  = 0  \f$
 *  - \f$ \rho'(x) \geq 0  \; \forall x\f$
 *  - \f$ \rho'(x) = 0  \implies \rho''(x) = 0 \; \forall x\f$
 */
class Loss
{
public:
  /**
   * @brief Constructor.
   *
   * @param scaling loss function scaling \f$ k \f$.
   */
  Loss(double scaling = 1.);

  /**
   * @brief Destructor.
   */
  virtual ~Loss();

  /**
   * @brief Change scaling \f$k\f$.
   */
  void set_scaling(double scaling);

  /**
   * @brief Evaluate loss function.
   *
   * @param x value of squared residual (must be positive).
   *
   * @return k^2 rho(x / k^2)
   */
  double operator()(double x) const;

  /**
   * @brief Evaluate loss function derivatives.
   *
   * @param x value of squared residual (must be positive).
   *
   * @return {drho/dx, (1 / k^2) d2rho/dx2}
   */
  std::pair<double, double> derivatives(double x) const;

  /**
   * @brief Calculate {alpha, sqrt(drho)} associated with effective squared error.
   *
   * @param x value of squared residual.
   *
   * @return {alpha, sqrt(drho)}
   *
   * The alpha value is s.t.
   * \f[
   *   \alpha^2 - 2 \alpha - 2 \frac{\rho''}{\rho'} x = 0
   * \f]
   *
   * THEORY
   * ======
   *
   * The robustified loss is
   * \f[
   *  l(x) = \rho \left( r(x)^T r(x) \right).
   * \f]
   *
   * We want to find \f$ \tilde r \f$ and \f$ \tilde J \f$ s.t.
   * \f[
   *   l(x) \approx \left\| \tilde r + \tilde J x \right\|^2,
   * \f]
   * because then we can apply regular least squares methods to the adjusted
   * residual and jacobian \f$ (\tilde r, \tilde J) \f$.
   *
   * It can be shown that
   * \f[
   *   \tilde r = \frac{\sqrt{\rho'}}{1 - \alpha} r,  \\
   *   \tilde J = \sqrt{\rho'} \left( I - \alpha \frac{rr'}{\| r \|^2} \right) J,
   * \f]
   * where \f$ \alpha \f$ solves
   * \f[
   *  \alpha^2 - 2 \alpha - 2 \frac{\rho''}{\rho'} \| r \|^2 = 0,
   * \f]
   * satisfies the desired properties.
   *
   * There are two kinds of updates involved:
   *  - \f$ \sqrt{\rho} \f$ is a re-weighting of the residual.
   *  - \f$ -\alpha \frac{r'r}{\|r\|^2} \f$ is a rank-1 Jacobian update.
   */
  std::pair<double, double> alpha(double x) const;

protected:
  /**
   * @brief Evaluate unscaled loss function and derivatives.
   *
   * @param x point of evaluation.
   *
   * @return {rho(x), drho/dx, d2rho/dx2}
   */
  virtual std::array<double, 3> eval(const double x) const = 0;

private:
  double m_k2;
};

};  // namespace smooth::calib
