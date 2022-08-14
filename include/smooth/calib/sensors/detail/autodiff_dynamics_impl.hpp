// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

// clang-format off
#include <smooth/compat/autodiff.hpp>
// clang-format on

#include <smooth/diff.hpp>

#include "../autodiff_dynamics.hpp"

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
  return std::get<1>(smooth::diff::dr<1, smooth::diff::Type::Autodiff>(
    m_f, smooth::wrt(t, x, v, phi), std::index_sequence<1>{}));
}

template<typename F>
Mat6d AutodiffDynamics<F>::df_dv(double t, const SE3d & x, const Vec6d & v, const VecXd & phi) const
{
  return std::get<1>(smooth::diff::dr<1, smooth::diff::Type::Autodiff>(
    m_f, smooth::wrt(t, x, v, phi), std::index_sequence<2>{}));
}

template<typename F>
Mat6xd AutodiffDynamics<F>::df_dphi(
  double t, const SE3d & x, const Vec6d & v, const VecXd & phi) const
{
  if (intr()->dof() > 0) {
    return std::get<1>(smooth::diff::dr<1, smooth::diff::Type::Autodiff>(
      m_f, smooth::wrt(t, x, v, phi), std::index_sequence<3>{}));
  }
  return Mat6xd::Zero(6, 0);
}

}  // namespace smooth::calib
