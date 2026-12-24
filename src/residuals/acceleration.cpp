// Copyright (C) 2022 Petter Nilsson. MIT License.

// clang-format off
#include <smooth/compat/autodiff.hpp>
// clang-format on

#include "smooth/calib/residuals/acceleration.hpp"

#include <ezconfig/factory.hpp>
#include <ezconfig/yaml_types/eigen.hpp>
#include <ezconfig/yaml_types/hana.hpp>
#include <ezconfig/yaml_types/stl.hpp>
#include <smooth/diff.hpp>
#include <yaml-cpp/yaml.h>

namespace smooth::calib {

inline const auto accel_h = []<typename T>(
                              const SE3<T> & P_WS,
                              const Tangent<SE3<T>> & v_S,
                              const Tangent<SE3<T>> & a_S,
                              const Eigen::Vector3<T> & b,
                              const Eigen::Vector3<T> & s,
                              const Eigen::Vector<T, 6> & cs,
                              const T & g) -> Eigen::Vector3<T> {
  const Eigen::Matrix3<T> CS = Accelerometer::CrossSensitivityMatrix(cs);

  const Eigen::Vector3<T> g_W{T(0), T(0), g};

  // Differentiate world velocity R_WS * v_linear and express the result in sensor axes.
  const Eigen::Vector3<T> acc = a_S.template head<3>() + v_S.template tail<3>().cross(v_S.template head<3>());
  return (Eigen::Vector3<T>::Ones() + s).asDiagonal() * CS * (acc + P_WS.so3().inverse() * g_W + b);
};

AccelerationResidual::AccelerationResidual(
  const std::shared_ptr<const Accelerometer> & sensor, double t_S, const Vec3d & y, const Mat3d & sqrt_inf, double g)
    : m_g(g), m_y(y), m_sqrt_inf(sqrt_inf)
{
  // grab dependent expressions from sensor
  m_P_WS              = sensor->P_WS(t_S);
  m_v_S               = sensor->v_S(t_S);
  m_a_S               = sensor->a_S(t_S);
  m_bias              = sensor->bias(t_S);
  m_scaling           = sensor->scaling(t_S);
  m_cross_sensitivity = sensor->cross_sensitivity(t_S);

  // register expressions as dependencies
  register_static_dep(m_P_WS);
  register_static_dep(m_v_S);
  register_static_dep(m_a_S);
  register_static_dep(m_bias);
  register_static_dep(m_scaling);
  register_static_dep(m_cross_sensitivity);
}

double AccelerationResidual::g() const { return m_g; }

std::vector<std::unique_ptr<Residual>>
AccelerationResidual::Create(const AccelerationResidual::Config & config, const Residual::FactoryArg & args)
{
  const auto & dataset_var = args.data.at(config.dataset);
  const auto & sensor_ptr  = args.sensors.at(config.accelerometer);

  const auto typed_dataset    = std::get<TypedTimeSeries<Vec3d>>(dataset_var);
  const auto typed_sensor_ptr = std::dynamic_pointer_cast<const Accelerometer>(sensor_ptr);

  std::vector<std::unique_ptr<Residual>> ret;
  for (const auto & sample : typed_dataset) {
    const auto t_rel = std::chrono::duration_cast<std::chrono::duration<double>>(sample.t_S - args.t_ref).count();
    ret.push_back(std::make_unique<AccelerationResidual>(
      typed_sensor_ptr, t_rel, sample.y, config.sqrt_inf.asDiagonal(), config.g));
  }
  return ret;
}

Eigen::Index AccelerationResidual::dof() const { return 3; }

void AccelerationResidual::eval_impl(
  Eigen::VectorXd & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das) const
{
  const auto & P_WS = ys.at(m_P_WS.get()).get<SE3d>();
  const auto & v_S  = ys.at(m_v_S.get()).get<Vec6d>();
  const auto & a_S  = ys.at(m_a_S.get()).get<Vec6d>();
  const auto & b    = ys.at(m_bias.get()).get<Vec3d>();
  const auto & s    = ys.at(m_scaling.get()).get<Vec3d>();
  const auto & cs   = ys.at(m_cross_sensitivity.get()).get<Vec6d>();

  if (!dx_das.has_value()) {
    x = m_sqrt_inf * (accel_h(P_WS, v_S, a_S, b, s, cs, m_g) - m_y);
  } else {
    assert(dys_das.has_value());

    auto [x_loc, dx_dys_loc] = diff::dr<1, diff::Type::Autodiff>(accel_h, wrt(P_WS, v_S, a_S, b, s, cs, m_g));

    x = m_sqrt_inf * (x_loc - m_y);

    dx_dys_loc.applyOnTheLeft(m_sqrt_inf);

    dx_das.value().get().set_zero();
    dys_das.value().get().add_with_chain_rule(dx_das.value().get(), m_P_WS.get(), dx_dys_loc.middleCols<6>(0));
    dys_das.value().get().add_with_chain_rule(dx_das.value().get(), m_v_S.get(), dx_dys_loc.middleCols<6>(6));
    dys_das.value().get().add_with_chain_rule(dx_das.value().get(), m_a_S.get(), dx_dys_loc.middleCols<6>(12));
    dys_das.value().get().add_with_chain_rule(dx_das.value().get(), m_bias.get(), dx_dys_loc.middleCols<3>(18));
    dys_das.value().get().add_with_chain_rule(dx_das.value().get(), m_scaling.get(), dx_dys_loc.middleCols<3>(21));
    dys_das.value().get().add_with_chain_rule(
      dx_das.value().get(), m_cross_sensitivity.get(), dx_dys_loc.middleCols<6>(24));
  }
}

}  // namespace smooth::calib

CALIB_RESIDUAL_REGISTER("!acceleration", smooth::calib::AccelerationResidual);
