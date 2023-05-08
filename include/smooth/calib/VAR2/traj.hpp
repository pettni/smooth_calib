// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include <memory>

#include <smooth/lie_groups/scalar.hpp>

#include "expr.hpp"

namespace smooth::calib {

template<LieGroup X>
static inline auto ZeroExpr = []() -> std::shared_ptr<const Expr<X>> {
  auto ret = ConstantExpr<Tangent<X>>::CreateIdentity();
  ret->set_name("zero");
  return ret;
}();

/**
 * @brief Trajectory
 *
 * A trajectory is a function z = f(t, xs...) where xs... are other trajectories or expressions.
 *
 * TODO: Remember emitted expressions so that we can return the same copies when the same time is requested.
 */
template<LieGroup X>
class Traj
{
public:
  /// @brief Time interval [t0, t1) where trajectory is defined.
  virtual std::pair<double, double> tlim() const = 0;

  /// @brief Evaluate trajectory value at time point.
  virtual std::shared_ptr<const Expr<X>> x(std::shared_ptr<const Expr<double>> t) const = 0;

  /// @brief Evaluate trajectory velocity at time point.
  virtual std::shared_ptr<const Expr<Tangent<X>>> v(std::shared_ptr<const Expr<double>> t) const = 0;

  /// @brief Evaluate trajectory acceleration at time point.
  virtual std::shared_ptr<const Expr<Tangent<X>>> a(std::shared_ptr<const Expr<double>> t) const = 0;

  /// @brief Evaluate trajectory jerk at time point.
  virtual std::shared_ptr<const Expr<Tangent<X>>> j(std::shared_ptr<const Expr<double>> t) const = 0;

  /// @brief Evaluate trajectory at constant point.
  std::shared_ptr<const Expr<X>> x_const(double t) const { return this->x(ConstantExpr<double>::Create(t)); }
  std::shared_ptr<const Expr<X>> v_const(double t) const { return this->v(ConstantExpr<double>::Create(t)); }
  std::shared_ptr<const Expr<X>> a_const(double t) const { return this->a(ConstantExpr<double>::Create(t)); }
  std::shared_ptr<const Expr<X>> j_const(double t) const { return this->j(ConstantExpr<double>::Create(t)); }

  void set_name(std::string_view name) { m_name = name; }

  std::string name() const
  {
    if (m_name.has_value()) {
      return *m_name;
    } else {
      return std::to_string(reinterpret_cast<uintptr_t>(this));
    }
  }

protected:
  Traj() = default;

private:
  std::optional<std::string> m_name;
};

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
  static std::shared_ptr<ConstantTraj<X>> CreateFromExpr(std::shared_ptr<const Expr<X>> expr)
  {
    return std::shared_ptr<ConstantTraj<X>>(new ConstantTraj<X>(std::move(expr)));
  }

  /// Overrides
  std::pair<double, double> tlim() const override
  {
    static constexpr auto inf = std::numeric_limits<double>::infinity();
    return {-inf, inf};
  };
  std::shared_ptr<const Expr<X>> x(std::shared_ptr<const Expr<double>>) const override { return m_expr; };
  std::shared_ptr<const Expr<Tangent<X>>> v(std::shared_ptr<const Expr<double>>) const override
  {
    return ZeroExpr<Tangent<X>>;
  };
  std::shared_ptr<const Expr<Tangent<X>>> a(std::shared_ptr<const Expr<double>>) const override
  {
    return ZeroExpr<Tangent<X>>;
  };
  std::shared_ptr<const Expr<Tangent<X>>> j(std::shared_ptr<const Expr<double>>) const override
  {
    return ZeroExpr<Tangent<X>>;
  };

private:
  ConstantTraj(std::shared_ptr<const Expr<X>> expr) : m_expr(std::move(expr))
  {
    this->set_name(fmt::format("{}_t", m_expr->name()));
  }

  std::shared_ptr<const Expr<X>> m_expr;
};

}  // namespace smooth::calib
