// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "dynamics.hpp"

namespace smooth::calib {

/**
 * @brief Dynamics with derivatives handled through automatic differentiation.
 *
 * f: (R, SE3, R6, Rk) -> R6
 *
 * @tparam F type with differentiable operator() that defines ODE.
 */
template<typename F>
class AutodiffDynamics : public Dynamics
{
public:
  /**
   * @brief Constructor.
   * @param name model name.
   * @param n_phi number of model parameters.
   * @param f differentiable model of dynamics (lvalue).
   */
  AutodiffDynamics(std::string name, int n_phi, const F & f);

  /**
   * @brief Constructor.
   * @param name model name.
   * @param n_phi number of model parameters.
   * @param f differentiable model of dynamics (rvalue).
   */
  AutodiffDynamics(std::string name, int n_phi, F && f);

  Vec6d f(double t, const SE3d & x, const Vec6d & v, const VecXd & phi) const override;
  Mat6d df_dx(double t, const SE3d & x, const Vec6d & v, const VecXd & phi) const override;
  Mat6d df_dv(double t, const SE3d & x, const Vec6d & v, const VecXd & phi) const override;
  Mat6xd df_dphi(double t, const SE3d & x, const Vec6d & v, const VecXd & phi) const override;

private:
  F m_f;
};

}  // namespace smooth::calib

#include "detail/autodiff_dynamics_impl.hpp"
