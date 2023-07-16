#pragma once

#include "../traj.hpp"

namespace smooth::calib {

/**
 * @brief An Expr wrapped as a trajectory.
 */
template<LieGroup X>
class ConstantTraj : public Traj<X>
{
public:
  /**
   * @brief Construct from expression.
   */
  static std::shared_ptr<ConstantTraj<X>> CreateFromExpr(std::shared_ptr<const Expr<X>> expr);

  /**
   * @brief Construct from a value.
   */
  static std::shared_ptr<ConstantTraj<X>> CreateFromVal(const X & x);

  /// Overrides
  std::pair<double, double> tlim() const override;
  std::shared_ptr<const Expr<X>> x(std::shared_ptr<const Expr<double>>) const override;
  std::shared_ptr<const Expr<Tangent<X>>> v(std::shared_ptr<const Expr<double>>) const override;
  std::shared_ptr<const Expr<Tangent<X>>> a(std::shared_ptr<const Expr<double>>) const override;
  std::shared_ptr<const Expr<Tangent<X>>> j(std::shared_ptr<const Expr<double>>) const override;

private:
  ConstantTraj(std::shared_ptr<const Expr<X>> expr);

  std::shared_ptr<const Expr<X>> m_expr;
};

}  // namespace smooth::calib

#include "detail/constant_impl.hpp"
