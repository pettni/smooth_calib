#pragma once

#include "../traj.hpp"

namespace smooth::calib {

struct ConstantTrajConfig
{
  /// @brief Name of trajectory.
  std::optional<std::string> name{};
  /// @brief Expression for the constant trajectory.
  std::string expr{};
};

/**
 * @brief An Expr wrapped as a trajectory.
 */
template<LieGroup X>
class ConstantTraj : public Traj<X>
{
public:
  /**
   * @brief Create from config.
   */
  ConstantTraj(const ConstantTrajConfig & cfg, const TrajBase::FactoryArg & args);

  /**
   * @brief Construct from expression.
   */
  static std::shared_ptr<ConstantTraj<X>> CreateFromExpr(std::shared_ptr<const Expr<X>> expr);

  /**
   * @brief Construct from a value.
   */
  static std::shared_ptr<ConstantTraj<X>> CreateFromVal(const X & x);

  /// Overrides
  Eigen::Index dof() const override;
  std::pair<double, double> tlim() const override;
  std::shared_ptr<const Expr<X>> x(std::shared_ptr<const Expr<double>>) const override;
  std::shared_ptr<const Expr<Tangent<X>>> v(std::shared_ptr<const Expr<double>>) const override;
  std::shared_ptr<const Expr<Tangent<X>>> a(std::shared_ptr<const Expr<double>>) const override;
  std::shared_ptr<const Expr<Tangent<X>>> j(std::shared_ptr<const Expr<double>>) const override;

private:
  ConstantTraj(std::shared_ptr<const Expr<X>> expr);

public:
  std::shared_ptr<const Expr<X>> expr_;
};

}  // namespace smooth::calib

#include "detail/constant_impl.hpp"
