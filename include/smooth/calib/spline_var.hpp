// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <span>

#include <smooth/concepts/lie_group.hpp>

#include "variable.hpp"
#include "variable_manager.hpp"

namespace smooth::calib {

inline constexpr auto identity_motion = [](double) -> SE3d { return SE3d::Identity(); };

/**
 * @brief Time-dependent variable x(t) defined as an order K B-spline.
 *
 * @tparam X variable type.
 * @tparam K B-spline degree.
 */
template<LieGroup X, std::size_t K = 3>
class SplineVar
{
public:
  using MaybeTangent   = std::optional<Eigen::Ref<Tangent<X>>>;
  using SplineDer      = Eigen::Matrix<double, Dof<X>, Dof<X> *(K + 1)>;
  using MaybeSplineDer = std::optional<Eigen::Ref<SplineDer>>;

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

  /**
   * @brief Number of knots.
   */
  std::size_t n_knots() const;

  /**
   * @brief Minimal time.
   */
  double t_min() const;

  /**
   * @brief Maximal time.
   */
  double t_max() const;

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
   * @param[out] v_B return dx/dt (velocity)
   * @param[out] a_B return d^2x/dt^2 (acceleration)
   * @param[out] j_B return d^3x/dt^3 (jerk)
   *
   * @return x(t)
   */
  X operator()(
    std::span<const X> xs, double t, MaybeTangent v_B = {}, MaybeTangent a_B = {}, MaybeTangent j_B = {}) const;

  /**
   * @brief As above, but takes in values in VariableManager.
   */
  X operator()(
    const VariableManager & vm, double t, MaybeTangent v_B = {}, MaybeTangent a_B = {}, MaybeTangent j_B = {}) const;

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
  SplineDer dx_dxs(std::span<const X> xs, double t, MaybeSplineDer dv_dxs = {}, MaybeSplineDer da_dxs = {}) const;

  /**
   * @brief As above, but takes in values in VariableManager.
   */
  SplineDer dx_dxs(const VariableManager & vm, double t, MaybeSplineDer dv_dxs = {}, MaybeSplineDer da_dxs = {}) const;

  /**
   * @brief Access all atomic variables.
   */
  const std::vector<Var<X>> & atomic_vars() const;

  /**
   * @brief Access all atomic variables (mutable).
   */
  std::vector<Var<X>> & atomic_vars();

  /**
   * @brief Get atomic variables that are active at time.
   */
  std::array<const VarBase *, K + 1> atomic_var_ptrs(double t) const;

private:
  SplineVar();

  /// @brief Helper function for value evaluation
  X eval_x(std::ranges::sized_range auto xs, double t, MaybeTangent v_B, MaybeTangent a_B, MaybeTangent j_B) const;

  /// @brief Helper function for derivative evaluation
  SplineDer eval_dx_dxs(std::ranges::sized_range auto xs, double t, MaybeSplineDer dv_dxs, MaybeSplineDer da_dxs) const;

  /// @brief Normalized spline evaluation time
  std::pair<std::size_t, double> get_istar_u(double t) const;

  double m_tmin{}, m_dt{};
  std::vector<Var<X>> m_atomic_vars{};
};

}  // namespace smooth::calib
