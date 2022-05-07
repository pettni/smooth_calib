#pragma once

#include <optional>

#include "residual_group.hpp"
#include "variable_manager.hpp"

namespace smooth::calib {

/**
 * @brief A residual is a function
 *  h : X -> Rn,
 * where X is the set of all optimization variables.
 *
 *  - spline coefficients
 *  - sensor extrinsics
 *  - sensor intrinsics
 *  - residual group variables
 *  - residual variables
 */
class Residual
{
public:
  struct JacobianBlock
  {
    /// @brief Variable index \f$ x_i \f$.
    std::size_t idx;
    /// @brief Derivative of residual w.r.t. xi: \f$ \mathrm{d}^r h_{x_i} \f$. Must be of size n_y x
    /// dof(xi)
    Eigen::MatrixXd J;
  };

  virtual ~Residual();

  /**
   * @brief Number of residuals.
   */
  virtual int n_y() const = 0;

  /**
   * @brief Return associated Sensors.
   */
  virtual std::vector<std::shared_ptr<Sensor>> sensors() const;

  /**
   * @brief Return associated residual groups.
   */
  virtual std::vector<std::shared_ptr<ResidualGroup>> groups() const;

  /**
   * @brief Residual value r(x).
   */
  virtual Eigen::VectorXd operator()(const VariableManager & vm) = 0;

  /**
   * @brief Residual jacobian blocks dr_x.
   */
  virtual std::vector<JacobianBlock> blocks(const VariableManager & vm) = 0;

protected:
  Residual(int n_y);

private:
  int m_n_y;
};

}  // namespace smooth::calib
