// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "../autodiff_dynamics.hpp"

#include <smooth/compat/autodiff.hpp>

#include <smooth/diff.hpp>

namespace smooth::calib {

template<typename F>
AutodiffDynamics<F>::AutodiffDynamics(std::string name, int n_phi, const F & f)
    : Dynamics(std::move(name), n_phi), m_f(f)
{}

template<typename F>
AutodiffDynamics<F>::AutodiffDynamics(std::string name, int n_phi, F && f)
    : Dynamics(std::move(name), n_phi), m_f(std::move(f))
{}

template<typename F>
Vec6d AutodiffDynamics<F>::f(double t, const SE3d & x, const Vec6d & v, const VecXd & phi) const
{
  return m_f(t, x, v, phi);
}

template<typename F>
Mat6d AutodiffDynamics<F>::df_dx(double t, const SE3d & x, const Vec6d & v, const VecXd & phi) const
{
  const auto f_diff = [&]<typename T>(const SE3<T> & x_ad) -> Eigen::Vector<T, 6> {
    const T t_ad                      = T(t);
    const Eigen::Vector<T, 6> v_ad    = v.template cast<T>();
    const Eigen::Vector<T, -1> phi_ad = phi.template cast<T>();
    return m_f(t_ad, x_ad, v_ad, phi_ad);
  };

  return std::get<1>(smooth::diff::dr<1, smooth::diff::Type::Autodiff>(f_diff, smooth::wrt(x)));
}

template<typename F>
Mat6d AutodiffDynamics<F>::df_dv(double t, const SE3d & x, const Vec6d & v, const VecXd & phi) const
{
  const auto f_diff = [&]<typename T>(const Eigen::Vector<T, 6> & v_ad) -> Eigen::Vector<T, 6> {
    const T t_ad                      = T(t);
    const SE3<T> x_ad                 = x.template cast<T>();
    const Eigen::Vector<T, -1> phi_ad = phi.template cast<T>();
    return m_f(t_ad, x_ad, v_ad, phi_ad);
  };

  return std::get<1>(smooth::diff::dr<1, smooth::diff::Type::Autodiff>(f_diff, smooth::wrt(v)));
}

template<typename F>
Mat6x AutodiffDynamics<F>::df_dphi(
  double t, const SE3d & x, const Vec6d & v, const VecXd & phi) const
{
  const auto f_diff = [&]<typename T>(const Eigen::VectorX<T> & phi_ad) -> Eigen::Vector<T, 6> {
    const T t_ad                   = T(t);
    const SE3<T> x_ad              = x.template cast<T>();
    const Eigen::Vector<T, 6> v_ad = v.template cast<T>();
    return m_f(t_ad, x_ad, v_ad, phi_ad);
  };

  return std::get<1>(smooth::diff::dr<1, smooth::diff::Type::Autodiff>(f_diff, smooth::wrt(phi)));
}

}  // namespace smooth::calib
