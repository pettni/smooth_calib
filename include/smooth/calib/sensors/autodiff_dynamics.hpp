// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <smooth/compat/autodiff.hpp>

#include <smooth/diff.hpp>

#include "dynamics.hpp"

namespace smooth::calib {

/**
 * @brief Dynamics with derivatives handled through automatic differentiation.
 */
template<typename F>
class AutodiffDynamics : public Dynamics
{
public:
  /**
   * @brief Constructor.
   * @param name model name.
   * @param n_phi number of model parameters.
   * @param f differentiable model of dynamics.
   */
  AutodiffDynamics(std::string name, int n_phi, const F & f)
      : Dynamics(std::move(name), n_phi), m_f(f)
  {}

  /**
   * @brief Constructor.
   * @param name model name.
   * @param n_phi number of model parameters.
   * @param f differentiable model of dynamics.
   */
  AutodiffDynamics(std::string name, int n_phi, F && f)
      : Dynamics(std::move(name), n_phi), m_f(std::move(f))
  {}

  Vec6d f(double t, const SE3d & x, const Vec6d & v, const VecXd & phi) const override
  {
    return m_f(t, x, v, phi);
  }

  Mat6d df_dx(double t, const SE3d & x, const Vec6d & v, const VecXd & phi) const override
  {
    const auto f_diff = [&]<typename T>(const SE3<T> & x_ad) -> Eigen::Vector<T, 6> {
      const T t_ad                      = T(t);
      const Eigen::Vector<T, 6> v_ad    = v.template cast<T>();
      const Eigen::Vector<T, -1> phi_ad = phi.template cast<T>();
      return m_f(t_ad, x_ad, v_ad, phi_ad);
    };

    return std::get<1>(smooth::diff::dr<1, smooth::diff::Type::Autodiff>(f_diff, smooth::wrt(x)));
  }

  Mat6d df_dv(double t, const SE3d & x, const Vec6d & v, const VecXd & phi) const override
  {
    const auto f_diff = [&]<typename T>(const Eigen::Vector<T, 6> & v_ad) -> Eigen::Vector<T, 6> {
      const T t_ad                      = T(t);
      const SE3<T> x_ad                 = x.template cast<T>();
      const Eigen::Vector<T, -1> phi_ad = phi.template cast<T>();
      return m_f(t_ad, x_ad, v_ad, phi_ad);
    };

    return std::get<1>(smooth::diff::dr<1, smooth::diff::Type::Autodiff>(f_diff, smooth::wrt(v)));
  }

  Mat6x df_dphi(double t, const SE3d & x, const Vec6d & v, const VecXd & phi) const override
  {
    const auto f_diff = [&]<typename T>(const Eigen::VectorX<T> & phi_ad) -> Eigen::Vector<T, 6> {
      const T t_ad                   = T(t);
      const SE3<T> x_ad              = x.template cast<T>();
      const Eigen::Vector<T, 6> v_ad = v.template cast<T>();
      return m_f(t_ad, x_ad, v_ad, phi_ad);
    };

    return std::get<1>(smooth::diff::dr<1, smooth::diff::Type::Autodiff>(f_diff, smooth::wrt(phi)));
  }

private:
  F m_f;
};

}  // namespace smooth::calib
