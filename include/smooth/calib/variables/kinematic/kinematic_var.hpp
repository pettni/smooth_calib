// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "../variable.hpp"

namespace smooth::calib {

/**
 * @brief Base class for a kinematic variable that can evaluate
 * position, velocity, acceleration, and jerk as a function of time.
 *
 * This is a composite variable that owns a set of underlying atomic variables.
 */
template<LieGroup X>
class KinematicVar
{
  static_assert(Dof<X> > 0, "Dof<X> must be static.");

public:
  using MaybeTangent       = std::optional<Eigen::Ref<Tangent<X>>>;
  using TrajectoryDer      = Eigen::Matrix<double, Dof<X>, -1>;
  using MaybeTrajectoryDer = std::optional<Eigen::Ref<TrajectoryDer>>;
  using VarMap             = std::unordered_map<const VarBase *, VarVariant>;

  virtual ~KinematicVar() = default;

  /**
   * @brief Time interval where kinematic variable is defined..
   *
   * @return {t_min, t_max}
   *
   * May be equal to [-inf, +inf). If t_min=tmax the interval is a singleton.
   */
  virtual std::pair<double, double> tlim() const = 0;

  /**
   * @brief Evaluate Trajectory at time.
   *
   * @param[in] vm variable values
   * @param[in] t evaluation time
   * @param[out] v velocity
   * @param[out] a acceleration
   * @param[out] j jerk
   *
   * @return x(t)
   *
   * @see eval_order() returns maximal time derivative order.
   */
  virtual X
  eval_x(const VarMap & vm, double t, MaybeTangent v = {}, MaybeTangent a = {}, MaybeTangent j = {}) const = 0;

  /**
   * @brief Evaluate Trajectory dervatives at time.
   *
   * Derivatives are returned as a matrix whose blocks are the derivatives w.r.t. the varibles obtained by
   * underlying_vars(t).
   *
   * @param[in] vm variable values
   * @param[in] t evaluation time
   * @param[out] dv_dxs derivative of velocity w.r.t. underlying vars (must be resized to correct number of columns)
   * @param[out] da_dxs derivative of acceleration w.r.t. underlying vars (must be resized to correct number of columns)
   *
   * @return dx_dxs derivative of value w.r.t. underlying vars
   *
   * @see eval_order() returns maximal time derivative order.
   *
   * @see underlying_vars(t) returns dependent variables. Use this to get the number of columns in output arguments.
   */
  virtual TrajectoryDer
  eval_dx_dxs(const VarMap & vm, double t, MaybeTrajectoryDer dv_dxs = {}, MaybeTrajectoryDer da_dxs = {}) const = 0;

  /**
   * @brief Get all underlying atomic variables.
   */
  virtual std::vector<const VarBase *> underlying_vars() const = 0;

  /**
   * @brief Get underlying dofs.
   */
  virtual std::size_t underlying_dofs(double t) const = 0;

  /**
   * @brief Get underlying atomic variables that are active at time t.
   */
  virtual std::vector<const VarBase *> underlying_vars(double t) const = 0;

  /**
   * @brief Evaluate trajectory at time.
   *
   * @tparam Order number of derivatives to return
   *
   * @param vm variable values
   * @param t evaluation time
   *
   * @return {x, dx/dt, d2x/dt2, ...}
   */
  template<int Order = 0>
  auto operator()(const VarMap & vm, double t) const;

  /**
   * @brief Evaluate trajectory derivative at time.
   *
   * @tparam Order number of derivatives to return
   *
   * @param vm variable values
   * @param t evaluation time
   *
   * @return {x, d(dx/dt)/dxs, d(d2x/dt2)/dxs, ...}
   */
  template<int Order = 0>
  auto dx_dxs(const VarMap & vm, double t) const;
};

}  // namespace smooth::calib

#include "detail/kinematic_var_impl.hpp"
