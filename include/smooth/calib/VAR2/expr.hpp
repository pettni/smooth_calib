// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include "expr_base.hpp"

namespace smooth::calib {

/**
 * @brief Expression
 *
 * An expression is a function x = f(ys...) where ys... are other expressions.
 *
 * All expressions depend on variables as...
 */
template<LieGroup X>
class Expr : public ExprBase
{
public:
  /**
   * @brief Evaluate expression.
   */
  X operator()(const ValueMap & ys) const;

  /**
   * @brief Evaluate expression and its derivatives.
   */
  std::pair<X, Der> operator()(const ValueMap & ys, const DerivativeMap & dys_das) const;

  /**
   * @brief Evaluate expression in place.
   */
  void eval(X & x, const ValueMap & ys) const;

  /**
   * @brief Evaluate expression and its derivatives in place.
   *
   * @param[out] x value
   * @param[out] dx_das derivative wrt atomics
   * @param[in] ys map containing dependent values
   * @param[in] dys_das map containing dependent derivativs
   */
  void eval(X & x, Der & dx_das, const ValueMap & ys, const DerivativeMap & dys_das) const;

  /// Overrides
  Eigen::Index dof() const override;
  void update(ValueMap & ys, MaybeRef<DerivativeMap> dys_das = {}) const override final;

protected:
  /**
   * @brief Evaluate expression and its derivatives.
   *
   * @param[out] x value z to update
   * @param[out] dx_das derivative dz/das... to update
   * @param[in] ys map with values xs
   * @param[in] dys_das map with derivatives dxs.../das...
   */
  virtual void
  eval_impl(X & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das) const = 0;
};

}  // namespace smooth::calib

#include "detail/expr_impl.hpp"
