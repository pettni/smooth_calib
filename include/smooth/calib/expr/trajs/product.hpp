// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include <smooth/lie_groups/scalar.hpp>

#include "../traj.hpp"

namespace smooth::calib {

struct ProductTrajConfig
{
  /// @brief Product name
  std::optional<std::string> name{};
  /// @brief Left-hand side expression.
  std::string lhs{};
  /// @brief Right-hand side expression.
  std::string rhs{};
};

/**
 * @brief A Lie group Product between Trajectories.
 */
template<LieGroup X>
class ProductTraj : public Traj<X>
{
public:
  /**
   * @brief Create from config.
   */
  ProductTraj(const ProductTrajConfig & cfg, const TrajBase::FactoryArg & args);

  /**
   * @brief Create a new expression z of type z = x o y, where o is Lie group composition.
   *
   * @param lhs left-hand side x of expression.
   * @param rhs right-hand side y of expression.
   */
  static std::shared_ptr<ProductTraj<X>> Create(std::shared_ptr<const Traj<X>> lhs, std::shared_ptr<const Traj<X>> rhs);

  /// Overrides
  Eigen::Index dof() const override;
  std::pair<double, double> tlim() const override;
  std::shared_ptr<const Expr<X>> x(std::shared_ptr<const Expr<double>> texpr) const override;
  std::shared_ptr<const Expr<Tangent<X>>> v(std::shared_ptr<const Expr<double>> texpr) const override;
  std::shared_ptr<const Expr<Tangent<X>>> a(std::shared_ptr<const Expr<double>> texpr) const override;
  std::shared_ptr<const Expr<Tangent<X>>> j(std::shared_ptr<const Expr<double>> texpr) const override;

private:
  ProductTraj(std::shared_ptr<const Traj<X>> lhs, std::shared_ptr<const Traj<X>> rhs);

public:
  std::shared_ptr<const Traj<X>> lhs_, rhs_;
};

}  // namespace smooth::calib

#include "detail/product_impl.hpp"
