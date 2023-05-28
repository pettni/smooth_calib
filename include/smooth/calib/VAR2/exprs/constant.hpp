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
  /// @brief Constructor.
  ConstantExpr(const X & x);

  /// @brief Constructor with rvalue.
  ConstantExpr(X && x);

  /// Constant value
  X m_x;
};

/**
 * @brief A global Identity expression.
 *
 * Can be used instead of creating a new expression.
 */
template<LieGroup X>
  requires(Dof<X> > 0)
static inline auto ZeroExpr = []() -> std::shared_ptr<const Expr<X>> {
  auto ret = ConstantExpr<Tangent<X>>::CreateIdentity();
  ret->set_name("global_zero");
  return ret;
}();

}  // namespace smooth::calib

#include "detail/constant_impl.hpp"
