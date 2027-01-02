// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include <smooth/concepts/lie_group.hpp>

#include "expr.hpp"
#include "var_base.hpp"

namespace smooth::calib {

template<LieGroup X>
class Var final : public Expr<X>, public VarBase
{
public:
  /**
   * @brief Configuration type.
   */
  struct Config
  {
    /// @brief prior value
    X prior_val;
    /// @brief std value
    Tangent<X> prior_std;
  };

  /**
   * @brief Create a variable from config.
   */
  Var(const Config & cfg, const ExprBase::FactoryArg &);

  /**
   * @brief Create a variable.
   *
   * @param prior_val variable prior value.
   * @param prior_std variable prior standard deviation.
   *
   * A negative standard deviation entry means that the corresponding degree of freedom will not be
   * optimized.
   */
  static std::shared_ptr<Var> Create(const X & prior_val, const Eigen::VectorXd & prior_std);

  /**
   * @brief Create a variable with standard deviation equal to [1, ..., 1].
   *
   * @param prior_val variable prior value.
   */
  static std::shared_ptr<Var> Create(const X & prior_val = Identity<X>());

  /**
   * @brief Create a fixed variable (standard deviation = -1 for all dof's).
   */
  static std::shared_ptr<Var> CreateFixed(const X & prior_val);

  /**
   * @brief Get variable prior value.
   */
  const X & prior_val() const;

  /**
   * @brief Get variable prior value (mutable).
   */
  X & prior_val();

  /// Expr overrides
  Eigen::Index dof() const override;  // also VarBase override
  void eval_impl(X &, MaybeRef<Der>, const ValueMap &, MaybeRef<const DerivativeMap>) const override;

  /// VarBase overrides
  std::any prior_val_any() const override;
  const Eigen::VectorXd & prior_std() const override;
  AnyManifold prior_val_any_manifold() const override;
  AnyManifold constrained_initial(const Eigen::VectorXi & fixed_dims) const override;
  AnyManifold constrained_value(const AnyManifold & point, PartialExprDerivative * seed) const override;
  Eigen::VectorXd & prior_std() override;

private:
  Var(const X & prior_val = Default<X>(), const Eigen::VectorXd & prior_std = Tangent<X>());

  X m_prior_val;
  Eigen::VectorXd m_prior_std;
};

}  // namespace smooth::calib
