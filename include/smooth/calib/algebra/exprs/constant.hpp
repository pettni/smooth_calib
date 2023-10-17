#pragma once

#include "expr.hpp"

namespace smooth::calib {

/**
 * @brief Expression that is constant.
 */
template<LieGroup X>
class ConstantExpr : public Expr<X>
{
public:
  /// @brief Constructor.
  ConstantExpr(const X & x);

  /// @brief Constructor with rvalue.
  ConstantExpr(X && x);

  /// @brief Constructor.
  ConstantExpr(const X & x, const ExprBase::FactoryArg &);

  /// @brief Construct Identity expression.
  static std::shared_ptr<ConstantExpr<X>> Create(const X & x);

  /// @brief Construct Identity expression.
  static std::shared_ptr<ConstantExpr<X>> CreateIdentity(Eigen::Index dof = -1);

  /// Overrides
  Eigen::Index dof() const override;

protected:
  void eval_impl(X & x, MaybeRef<Der> dx_das, const ValueMap &, MaybeRef<const DerivativeMap>) const override;

public:
  /// Constant value
  X x_;
};

/**
 * @brief Getter for a global Identity expression.
 *
 * Use this instead of creating a new expression to minimize total number of expressions.
 */
template<LieGroup X>
std::shared_ptr<const Expr<X>> gIdentityExpr(Eigen::Index dof = ::smooth::Dof<X>);

}  // namespace smooth::calib
