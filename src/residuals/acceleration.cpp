// Copyright (C) 2022 Petter Nilsson. MIT License.

// clang-format off
#include <smooth/compat/autodiff.hpp>
// clang-format on

#include "smooth/calib/residuals/acceleration.hpp"

#include <iostream>

#include <smooth/diff.hpp>

namespace smooth::calib {

inline const auto accel_h = []<typename T>(
                              const SE3<T> & P_WS,
                              const Tangent<SE3<T>> & a_S,
                              const Eigen::Vector3<T> & b,
                              const Eigen::Vector3<T> & s,
                              const Eigen::Vector<T, 6> & cs,
                              const T & g) -> Eigen::Vector3<T> {
  const Eigen::Matrix3<T> CS = Accelerometer::CrossSensitivityMatrix(cs);

  const Eigen::Vector3<T> g_W{T(0), T(0), g};

  return s.asDiagonal() * CS * (a_S.template head<3>() + P_WS.so3().inverse() * g_W + b);
};

AccelerationResidual::AccelerationResidual(
  const std::shared_ptr<const Accelerometer> & sensor, double t_S, const Vec3d & y, const Mat3d & sqrt_inf, double g)
    : m_g(g), m_y(y), m_sqrt_inf(sqrt_inf)
{
  // grab dependent expressions from sensor
  m_P_WS              = sensor->P_WS(t_S);
  m_a_S               = sensor->a_S(t_S);
  m_bias              = sensor->bias(t_S);
  m_scaling           = sensor->scaling(t_S);
  m_cross_sensitivity = sensor->cross_sensitivity(t_S);

  // register expressions as dependencies
  register_static_dep(m_P_WS);
  register_static_dep(m_a_S);
  register_static_dep(m_bias);
  register_static_dep(m_scaling);
  register_static_dep(m_cross_sensitivity);
}

double AccelerationResidual::g() const { return m_g; }

Eigen::Index AccelerationResidual::dof() const { return 3; }

void AccelerationResidual::eval_impl(
  Eigen::VectorXd & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das) const
{
  const auto & P_WS = std::any_cast<SE3d>(ys.at(m_P_WS.get()));
  const auto & a_S  = std::any_cast<Vec6d>(ys.at(m_a_S.get()));
  const auto & b    = std::any_cast<Vec3d>(ys.at(m_bias.get()));
  const auto & s    = std::any_cast<Vec3d>(ys.at(m_scaling.get()));
  const auto & cs   = std::any_cast<Vec6d>(ys.at(m_cross_sensitivity.get()));

  if (!dx_das.has_value()) {
    x = m_sqrt_inf * (accel_h(P_WS, a_S, b, s, cs, m_g) - m_y);
  } else {
    assert(dys_das.has_value());

    auto [x_loc, dx_dys_loc] = diff::dr<1, diff::Type::Autodiff>(accel_h, wrt(P_WS, a_S, b, s, cs, m_g));

    x = m_sqrt_inf * (x_loc - m_y);

    dx_dys_loc.applyOnTheLeft(m_sqrt_inf);

    dx_das.value().get().set_zero();
    dys_das.value().get().add_with_chain_rule(dx_das.value().get(), m_P_WS.get(), dx_dys_loc.middleCols<6>(0));
    dys_das.value().get().add_with_chain_rule(dx_das.value().get(), m_a_S.get(), dx_dys_loc.middleCols<6>(6));
    dys_das.value().get().add_with_chain_rule(dx_das.value().get(), m_bias.get(), dx_dys_loc.middleCols<3>(12));
    dys_das.value().get().add_with_chain_rule(dx_das.value().get(), m_scaling.get(), dx_dys_loc.middleCols<3>(15));
    dys_das.value().get().add_with_chain_rule(
      dx_das.value().get(), m_cross_sensitivity.get(), dx_dys_loc.middleCols<6>(18));
  }
}

}  // namespace smooth::calib
