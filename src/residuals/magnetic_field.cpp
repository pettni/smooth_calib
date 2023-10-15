// Copyright (C) 2022 Petter Nilsson. MIT License.

// clang-format off
#include <smooth/compat/autodiff.hpp>
// clang-format on

#include "smooth/calib/residuals/magnetic_field.hpp"

#include <ezconfig/factory.hpp>
#include <ezconfig/yaml_types/eigen.hpp>
#include <ezconfig/yaml_types/hana.hpp>
#include <ezconfig/yaml_types/stl.hpp>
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

std::vector<std::unique_ptr<Residual>>
MagneticFieldResidual::Create(const MagneticFieldResidual::Config & config, const Residual::FactoryArg & args)
{
  const auto & dataset_var = args.data.at(config.dataset);
  const auto & sensor_ptr  = args.sensors.at(config.magnetometer);

  const auto typed_dataset    = std::get<TypedTimeSeries<Vec3d>>(dataset_var);
  const auto typed_sensor_ptr = std::dynamic_pointer_cast<const Magnetometer>(sensor_ptr);

  std::vector<std::unique_ptr<Residual>> ret;
  for (const auto & sample : typed_dataset) {
    const auto t_rel = std::chrono::duration_cast<std::chrono::duration<double>>(sample.t_S - args.t_ref).count();
    ret.push_back(
      std::make_unique<MagneticFieldResidual>(typed_sensor_ptr, t_rel, sample.y, config.sqrt_inf.asDiagonal()));
  }
  return ret;
}

Eigen::Index MagneticFieldResidual::dof() const { return 3; }

void MagneticFieldResidual::eval_impl(
  Eigen::VectorXd & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das) const
{
  const auto * P_WS_ptr = m_P_WS.get();
  const auto * incl_ptr = m_sensor->inclination_.get();

  const auto & P_WS = ys.at(P_WS_ptr).get<SE3d>();
  const auto & incl = ys.at(incl_ptr).get<double>();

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

CALIB_RESIDUAL_REGISTER("!magnetic_field", smooth::calib::MagneticFieldResidual);
