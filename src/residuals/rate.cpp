
// clang-format off
#include <iostream>
#include <smooth/compat/autodiff.hpp>
// clang-format on

#include "smooth/calib/residuals/rate.hpp"

#include <smooth/diff.hpp>

#include "smooth/calib/expr/trajs/constant.hpp"
#include "smooth/calib/expr/trajs/product.hpp"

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

RateResidual::RateResidual(const RateResidual::Config & config, const Residual::FactoryArg & args) {}

Eigen::Index RateResidual::dof() const { return 3; }

void RateResidual::eval_impl(
  Eigen::VectorXd & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das) const
{
  const auto & v_S = std::any_cast<Vec6d>(ys.at(m_v_S.get()));
  const auto & b   = std::any_cast<Vec3d>(ys.at(m_bias.get()));
  const auto & s   = std::any_cast<Vec3d>(ys.at(m_scaling.get()));
  const auto & cs  = std::any_cast<Vec6d>(ys.at(m_cross_sensitivity.get()));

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
