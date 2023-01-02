// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <span>

#include <smooth/concepts/lie_group.hpp>

#include "kinematic_var.hpp"

namespace smooth::calib {

inline constexpr auto identity_motion = [](double) -> SE3d { return SE3d::Identity(); };

/**
 * @brief Time-dependent variable x(t) defined as an order K B-spline
 * over a bounded time interval..
 *
 * @tparam X variable type.
 * @tparam K B-spline degree.
 */
template<LieGroup X, std::size_t K = 3>
class SplineVar : public KinematicVar<X>
{
public:
  using Base = KinematicVar<X>;

  using MaybeTangent       = typename Base::MaybeTangent;
  using TrajectoryDer      = typename Base::TrajectoryDer;
  using MaybeTrajectoryDer = typename Base::MaybeTrajectoryDer;
  using VarMap             = typename Base::VarMap;

  /**
   * @brief Create a TimedependentVariable
   *
   * @param tmin, tmax time interval \f$ [t_{min}, t_{max}) \f$ on which variable is defined.
   * @param dt distance between spline knots.
   *
   * Dependent atomic variables are all initialized with prior = Identity, and stdev = [1 ... 1]
   */
  SplineVar(double t_min, double t_max, double dt);

  /**
   * @brief Create a SplineVar with given number of knots.
   */
  static std::shared_ptr<SplineVar> CreateWithKnots(double t_min, double dt, std::size_t n_knots);

  std::pair<double, double> tlim() const override;
  X eval_x(const VarMap & vm, double t, MaybeTangent v = {}, MaybeTangent a = {}, MaybeTangent j = {}) const override;
  TrajectoryDer eval_dx_dxs(
    const VarMap & vm, double t, MaybeTrajectoryDer dv_dxs = {}, MaybeTrajectoryDer da_dxs = {}) const override;
  std::vector<const VarBase *> underlying_vars() const override;
  std::size_t underlying_dofs(double t) const override;
  std::vector<const VarBase *> underlying_vars(double t) const override;

  /**
   * @brief Number of knots.
   */
  std::size_t n_knots() const;

  /**
   * @brief Initialize values of variable.
   *
   * @param prior_trajectory prior function
   */
  void initialize(const std::function<X(double)> & prior_trajectory);

  /**
   * @brief Evaluate x(t) and its derivatives w.r.t. time
   *
   * @param[in] xs values of atomic variables
   * @param[in] t evaluation time
   * @param[out] v return dx/dt (velocity)
   * @param[out] a return d^2x/dt^2 (acceleration)
   * @param[out] j return d^3x/dt^3 (jerk)
   *
   * @return x(t)
   */
  X eval_x(std::span<const X> xs, double t, MaybeTangent v = {}, MaybeTangent a = {}, MaybeTangent j = {}) const;

  /**
   * @brief Evaluate (right) Jacobian of x w.r.t. atomic variables
   *
   * @param[in] xs values of atomic variables
   * @param[in] t evaluation time
   * @param[out] dv_dxs derivative of velocity w.r.t. xs
   * @param[out] da_dxs derivative of acceleration w.r.t. xs
   *
   * @return d^r x_{xs}(t)
   */
  TrajectoryDer
  eval_dx_dxs(std::span<const X> xs, double t, MaybeTrajectoryDer dv_dxs = {}, MaybeTrajectoryDer da_dxs = {}) const;

  /**
   * @brief Access knots.
   */
  const std::vector<Var<X>> & knots() const;

  /**
   * @brief Access knots (mutable).
   */
  std::vector<Var<X>> & knots();

private:
  SplineVar();

  /// @brief Helper function for value evaluation
  X eval_x_impl(std::ranges::sized_range auto xs, double t, MaybeTangent v, MaybeTangent a, MaybeTangent j) const;

  /// @brief Helper function for derivative evaluation
  TrajectoryDer eval_dx_dxs_impl(
    std::ranges::sized_range auto xs, double t, MaybeTrajectoryDer dv_dxs, MaybeTrajectoryDer da_dxs) const;

  /// @brief Normalized spline evaluation time
  std::pair<std::size_t, double> get_istar_u(double t) const;

  double m_tmin{}, m_dt{};
  std::vector<Var<X>> m_atomic_vars{};
};

}  // namespace smooth::calib
