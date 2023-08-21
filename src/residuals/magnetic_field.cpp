// Copyright (C) 2022 Petter Nilsson. MIT License.

// clang-format off
#include <smooth/compat/autodiff.hpp>
// clang-format on

#include "smooth/calib/residuals/magnetic_field.hpp"

#include <smooth/diff.hpp>

namespace smooth::calib {

const inline auto magnetometer_h =
  []<typename T>(const SE3<T> & P_WS, const T & inclination_angle) -> Eigen::Vector3<T> {
  using std::cos, std::sin;

  const Eigen::Vector3<T> field_W{0., cos(inclination_angle), sin(inclination_angle)};  // ENU frame

  return P_WS.so3().inverse() * field_W;
};

MagneticFieldResidual::MagneticFieldResidual(
  const std::shared_ptr<const Magnetometer> & sensor, double t_S, const Vec3d & y, const Mat3d & sqrt_inf)
    : m_y(y), m_sqrt_inf(sqrt_inf), m_sensor(sensor)
{
  m_P_WS = m_sensor->P_WS(t_S);

  register_static_dep(m_P_WS.get());
  register_static_dep(m_sensor->inclination_.get());
}

Eigen::Index MagneticFieldResidual::dof() const { return 3; }

void MagneticFieldResidual::eval_impl(
  Eigen::VectorXd & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das) const
{
  const auto * P_WS_ptr = m_P_WS.get();
  const auto * incl_ptr = m_sensor->inclination_.get();

  const auto & P_WS = std::any_cast<SE3d>(ys.at(P_WS_ptr));
  const auto & incl = std::any_cast<double>(ys.at(incl_ptr));

  if (!dx_das.has_value()) {
    x = m_sqrt_inf * (magnetometer_h(P_WS, incl) - m_y);
  } else {
    assert(dys_das.has_value());

    auto [x_loc, dx_dys_loc] = diff::dr<1, diff::Type::Autodiff>(magnetometer_h, wrt(P_WS, incl));

    x = m_sqrt_inf * (x_loc - m_y);

    dx_dys_loc.applyOnTheLeft(m_sqrt_inf);

    dx_das.value().get().set_zero();
    dys_das.value().get().add_with_chain_rule(dx_das.value().get(), P_WS_ptr, dx_dys_loc.middleCols<6>(0));
    dys_das.value().get().add_with_chain_rule(dx_das.value().get(), incl_ptr, dx_dys_loc.middleCols<1>(6));
  }
}

}  // namespace smooth::calib
