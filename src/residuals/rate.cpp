
// clang-format off
#include <iostream>
#include <smooth/compat/autodiff.hpp>
// clang-format on

#include "smooth/calib/residuals/rate.hpp"

#include <smooth/diff.hpp>

#include "smooth/calib/expr/trajs/constant.hpp"
#include "smooth/calib/expr/trajs/product.hpp"
#include "smooth/calib/expr/utils.hpp"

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
  // create expression for time
  // TODO: create product expression so we don't have to go via traj
  auto t_S_traj = ConstantTraj<double>::CreateFromVal(t_S);
  auto t_W_traj = ProductTraj<double>::Create(gyro->t_WS_, t_S_traj);  // addition
  auto t_W_expr = t_W_traj->x_const(t_S);

  // create expressions for evaluation
  m_v_S               = gyro->P_WS_->v(t_W_expr);
  m_bias              = gyro->bias_->x_const(t_S);
  m_scaling           = gyro->scaling_->x_const(t_S);
  m_cross_sensitivity = gyro->cross_sensitivity_->x_const(t_S);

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
  const auto v_S = std::any_cast<Vec6d>(ys.at(m_v_S.get()));
  const auto b   = std::any_cast<Vec3d>(ys.at(m_bias.get()));
  const auto s   = std::any_cast<Vec3d>(ys.at(m_scaling.get()));
  const auto cs  = std::any_cast<Vec6d>(ys.at(m_cross_sensitivity.get()));

  if (!dx_das.has_value()) {
    x = m_sqrt_inf * (gyro_h(v_S, b, s, cs) - m_y);
  } else {
    auto [x_loc, dx_dys_loc] = diff::dr<1, diff::Type::Autodiff>(gyro_h, wrt(v_S, b, s, cs));

    x = m_sqrt_inf * (x_loc - m_y);

    dx_dys_loc.applyOnTheLeft(m_sqrt_inf);
    const std::array<std::pair<const ExprBase *, Eigen::Ref<Eigen::MatrixXd>>, 4> dx_dys{
      std::pair{m_v_S.get(), dx_dys_loc.middleCols<6>(0)},
      std::pair{m_bias.get(), dx_dys_loc.middleCols<3>(6)},
      std::pair{m_scaling.get(), dx_dys_loc.middleCols<3>(9)},
      std::pair{m_cross_sensitivity.get(), dx_dys_loc.middleCols<6>(12)},
    };

    assert(dys_das.has_value());
    product_rule(dx_das.value().get(), dx_dys, dys_das.value().get());
  }
}

}  // namespace smooth::calib
