
// clang-format off
#include <iostream>
#include <smooth/compat/autodiff.hpp>
// clang-format on

#include "smooth/calib/residuals/rate.hpp"

#include <ezconfig/yaml_types/eigen.hpp>
#include <ezconfig/yaml_types/hana.hpp>
#include <smooth/diff.hpp>
#include <yaml-cpp/yaml.h>

#include "smooth/calib/algebra/trajs/constant_impl.hpp"
#include "smooth/calib/algebra/trajs/product_impl.hpp"

namespace smooth::calib {

const inline auto gyro_h = []<typename T>(
                             const Tangent<SE3<T>> & v_S,
                             const Eigen::Vector3<T> & b,
                             const Eigen::Vector3<T> & s,
                             const Eigen::Vector<T, 6> & cs) -> Eigen::Vector3<T> {
  const Eigen::Matrix3<T> CS = Gyro::CrossSensitivityMatrix(cs);
  return (Eigen::Vector3<T>::Ones() + s).asDiagonal() * CS * (v_S.template tail<3>() + b);
};

RateResidual::RateResidual(
  const std::shared_ptr<const Gyro> & gyro, double t_S, const Eigen::Vector3d & y, const Eigen::Matrix3d & sqrt_inf)
    : m_y(y), m_sqrt_inf(sqrt_inf)
{
  // grab dependent expressions from sensor
  m_v_S               = gyro->v_S(t_S);
  m_bias              = gyro->bias(t_S);
  m_scaling           = gyro->scaling(t_S);
  m_cross_sensitivity = gyro->cross_sensitivity(t_S);

  // register expressions as dependencies
  register_static_dep(m_v_S);
  register_static_dep(m_bias);
  register_static_dep(m_scaling);
  register_static_dep(m_cross_sensitivity);
}

std::vector<std::unique_ptr<Residual>> RateResidual::Create(const Config & config, const Residual::FactoryArg & args)
{
  const auto & dataset_var = args.data.at(config.dataset);
  const auto & sensor_ptr  = args.sensors.at(config.gyro);

  const auto typed_dataset    = std::get<TypedTimeSeries<Vec3d>>(dataset_var);
  const auto typed_sensor_ptr = std::dynamic_pointer_cast<const Gyro>(sensor_ptr);

  std::vector<std::unique_ptr<Residual>> ret;
  for (const auto & sample : typed_dataset) {
    const auto t_rel = std::chrono::duration_cast<std::chrono::duration<double>>(sample.t_S - args.t_ref).count();
    ret.push_back(std::make_unique<RateResidual>(typed_sensor_ptr, t_rel, sample.y, config.sqrt_inf.asDiagonal()));
  }
  return ret;
}

Eigen::Index RateResidual::dof() const { return 3; }

void RateResidual::eval_impl(
  Eigen::VectorXd & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das) const
{
  const auto & v_S = ys.at(m_v_S.get()).get<Vec6d>();
  const auto & b   = ys.at(m_bias.get()).get<Vec3d>();
  const auto & s   = ys.at(m_scaling.get()).get<Vec3d>();
  const auto & cs  = ys.at(m_cross_sensitivity.get()).get<Vec6d>();

  if (!dx_das.has_value()) {
    x = m_sqrt_inf * (gyro_h(v_S, b, s, cs) - m_y);
  } else {
    assert(dys_das.has_value());

    auto [x_loc, dx_dys_loc] = diff::dr<1, diff::Type::Autodiff>(gyro_h, wrt(v_S, b, s, cs));

    x = m_sqrt_inf * (x_loc - m_y);

    dx_dys_loc.applyOnTheLeft(m_sqrt_inf);

    dx_das.value().get().set_zero();
    dys_das.value().get().add_with_chain_rule(dx_das.value().get(), m_v_S.get(), dx_dys_loc.middleCols<6>(0));
    dys_das.value().get().add_with_chain_rule(dx_das.value().get(), m_bias.get(), dx_dys_loc.middleCols<3>(6));
    dys_das.value().get().add_with_chain_rule(dx_das.value().get(), m_scaling.get(), dx_dys_loc.middleCols<3>(9));
    dys_das.value().get().add_with_chain_rule(
      dx_das.value().get(), m_cross_sensitivity.get(), dx_dys_loc.middleCols<6>(12));
  }
}

}  // namespace smooth::calib

CALIB_RESIDUAL_REGISTER("!rate", smooth::calib::RateResidual);
