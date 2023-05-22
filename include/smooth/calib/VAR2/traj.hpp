// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include <memory>
#include <optional>

#include <smooth/lie_groups/scalar.hpp>

#include "expr.hpp"

namespace smooth::calib {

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
  virtual ~Traj();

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
  std::shared_ptr<const Expr<X>> x_const(double t) const;
  std::shared_ptr<const Expr<Tangent<X>>> v_const(double t) const;
  std::shared_ptr<const Expr<Tangent<X>>> a_const(double t) const;
  std::shared_ptr<const Expr<Tangent<X>>> j_const(double t) const;

  void set_name(std::string_view name);

  std::string name() const;

protected:
  Traj();

private:
  std::optional<std::string> m_name;
};

}  // namespace smooth::calib

#include "detail/traj_impl.hpp"
