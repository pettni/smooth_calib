// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "../variable_manager.hpp"

namespace smooth::calib {

/**
 * @brief A residual is a function
 *  h : X -> R^{n_y},
 * where X is the set of all optimization variables.
 */
class Residual
{
public:
  /**
   * @brief Non-zero block of the jacobian of a residual w.r.t. a variable block.
   */
  struct JacobianBlock
  {
    /// @brief Variable x_i.
    const VarBase * var;
    /// @brief Derivative of residual w.r.t. xi: \f$ \mathrm{d}^r r_{x_i} \f$ of size n_y x dof(xi)
    Eigen::MatrixXd J;
    /// @brief Start row of block. Leave as 0 if derivative is w.r.t all elements in the residual.
    Eigen::Index row0 = 0;
  };

  virtual ~Residual();

  /**
   * @brief Number of residuals.
   */
  virtual Eigen::Index n_y() const = 0;

  /**
   * @brief Smallest and largest time that Residual needs kinematics information.
   *
   * Returns {inf, -inf} if kinematics information is not needed.
   */
  virtual std::pair<double, double> t_lim() const;

  /**
   * @brief Report all variables that are required to calculate Residual.
   *
   * It is the responsability of the optimizer to add all of those variables to the VariableManager
   * before calling operator() or Jblocks().
   */
  virtual std::vector<const VarBase *> variables() const;

  /**
   * @brief Residual value r(x).
   *
   * All variables registered in variables() are available in vm.
   */
  virtual Eigen::VectorXd operator()(const VariableManager & vm) const = 0;

  /**
   * @brief Residual jacobian blocks dr_x.
   *
   * This function should return d (r)_xi for all variables xi that were reported in variables().
   */
  virtual std::vector<JacobianBlock> Jblocks(const VariableManager & vm) const = 0;

  /**
   * @brief Loss-compensated residual value.
   */
  Eigen::VectorXd loss_robust(const VariableManager & vm) const;

  /**
   * @brief Loss-compensated jacobian blocks.
   */
  std::vector<JacobianBlock> Jblocks_robust(const VariableManager & vm) const;

protected:
  Residual();
};

}  // namespace smooth::calib
