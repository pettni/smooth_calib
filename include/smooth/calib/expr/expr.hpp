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
   * @brief Evaluate expression and its derivatives w.r.t. variables.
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
   * @param[out] dx_das derivative wrt variables
   * @param[in] ys value map containing values of dependent expressions
   * @param[in] dys_das derivative map containing derivatives of dependent expressions w.r.t. variables
   */
  void eval(X & x, Der & dx_das, const ValueMap & ys, const DerivativeMap & dys_das) const;

  /// Overrides
  Eigen::Index dof() const override;
  void update(ValueMap & ys, MaybeRef<DerivativeMap> dys_das = {}) const override final;

protected:
  /**
   * @brief Evaluate expression and its derivatives.
   *
   * @param[out] x value to update
   * @param[out] dx_das derivatives dx/das... to update
   * @param[in] ys map with values ys...
   * @param[in] dys_das map with derivatives dys.../das...
   */
  virtual void
  eval_impl(X & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das) const = 0;
};

}  // namespace smooth::calib

#include "detail/expr_impl.hpp"
