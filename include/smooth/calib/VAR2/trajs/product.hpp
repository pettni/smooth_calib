// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include <smooth/lie_groups/scalar.hpp>

#include "../traj.hpp"

namespace smooth::calib {

/**
 * @brief A Lie group Product between Trajectories.
 */
template<LieGroup X>
class ProductTraj : public Traj<X>
{
public:
  /**
   * @brief Create a new expression z of type z = x o y, where o is Lie group composition.
   *
   * @param lhs left-hand side x of expression.
   * @param rhs right-hand side y of expression.
   */
  static std::shared_ptr<ProductTraj<X>> Create(std::shared_ptr<const Traj<X>> lhs, std::shared_ptr<const Traj<X>> rhs);

  /// Overrides
  std::pair<double, double> tlim() const override;
  std::shared_ptr<const Expr<X>> x(std::shared_ptr<const Expr<double>> texpr) const override;
  std::shared_ptr<const Expr<Tangent<X>>> v(std::shared_ptr<const Expr<double>> texpr) const override;
  std::shared_ptr<const Expr<Tangent<X>>> a(std::shared_ptr<const Expr<double>> texpr) const override;
  std::shared_ptr<const Expr<Tangent<X>>> j(std::shared_ptr<const Expr<double>> texpr) const override;

private:
  ProductTraj(std::shared_ptr<const Traj<X>> lhs, std::shared_ptr<const Traj<X>> rhs);

  std::shared_ptr<const Traj<X>> m_lhs, m_rhs;
};

}  // namespace smooth::calib

#include "detail/product_impl.hpp"
