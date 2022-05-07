#pragma once

#include <optional>

#include "variable_manager.hpp"

namespace smooth::calib {

/**
 * @brief A residual is a function
 *  h : X -> Rn,
 * where X is the set of all optimization variables.
 */
class Residual
{
public:
  struct JacobianBlock
  {
    /// @brief Variable x_i.
    const VarBase * var;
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
   * @brief Smallest and largest time that Residual needs kinematics.
   *
   * Returns nullopt if not kinematics information is needed.
   */
  virtual std::optional<std::pair<double, double>> t_lim() const;

  /**
   * @brief Return associated variables.
   */
  virtual std::vector<const VarBase *> variables() const;

  /**
   * @brief Residual value r(x).
   */
  virtual Eigen::VectorXd operator()(const VariableManager & vm) const = 0;

  /**
   * @brief Residual jacobian blocks dr_x.
   */
  virtual std::vector<JacobianBlock> Jblocks(const VariableManager & vm) const = 0;

protected:
  Residual();
};

}  // namespace smooth::calib
