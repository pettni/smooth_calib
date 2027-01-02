// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include <any>

#include <smooth/concepts/lie_group.hpp>
#include <smooth/manifolds/any.hpp>

namespace smooth::calib {

struct PartialExprDerivative;

class VarBase
{
public:
  /**
   * @brief Destructor.
   */
  virtual ~VarBase() = default;

  /**
   * @brief Degrees of freedom of variable.
   */
  virtual Eigen::Index dof() const = 0;

  /**
   * @brief Variable prior value.
   */
  template<LieGroup X>
  const X & prior_val() const;

  /**
   * @brief Variable prior value (mutable).
   */
  template<LieGroup X>
  X & prior_val();

  /**
   * @brief Get variable prior value as std::any.
   */
  virtual std::any prior_val_any() const = 0;

  /**
   * @brief Get variable prior as AnyManifold.
   */
  virtual AnyManifold prior_val_any_manifold() const = 0;

  /// Build a fixed-origin parameterization before erasing the variable's group type.
  virtual AnyManifold constrained_initial(const Eigen::VectorXi & fixed_dims) const = 0;

  /// Evaluate a constrained variable and optionally its current tangent map.
  virtual AnyManifold constrained_value(const AnyManifold & point, PartialExprDerivative * seed) const = 0;

  /**
   * @brief Get variable prior standard deviation.
   */
  virtual const Eigen::VectorXd & prior_std() const = 0;

  /**
   * @brief Get variable prior standard deviation (mutable).
   */
  virtual Eigen::VectorXd & prior_std() = 0;

protected:
  VarBase() = default;
};

}  // namespace smooth::calib

#include "var_base_impl.hpp"
