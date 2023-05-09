#pragma once

#include "../expr.hpp"

namespace smooth::calib {

/**
 * @brief Expression that is constant.
 */
template<LieGroup X>
class ConstantExpr : public Expr<X>
{
public:
  /// @brief Construct Identity expression.
  static std::shared_ptr<ConstantExpr<X>> Create(const X & x);

  /// @brief Construct Identity expression.
  static std::shared_ptr<ConstantExpr<X>> CreateIdentity(Eigen::Index dof = -1);

  /// Overrides
  Eigen::Index dof() const override;

protected:
  void eval_impl(X & x, MaybeRef<Der> dx_das, const ValueMap &, MaybeRef<const DerivativeMap>) const override;

private:
  /**
   * @brief Construct constant expression.
   * @param x expression value.
   */
  ConstantExpr(const X & x);

  /// @brief As above but with rvalue.
  ConstantExpr(X && x);

  X m_x;
};

}  // namespace smooth::calib

#include "detail/constant_impl.hpp"
