// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/residuals/dynamics.hpp"

namespace smooth::calib {

DynamicsResidual::DynamicsResidual(const std::shared_ptr<const Dynamics> & sensor, double t_S, const Mat6d & sqrt_inf)
    : m_t_S(t_S), m_sqrt_inf(sqrt_inf), m_sensor(sensor)
{
  m_P_WS = m_sensor->P_WS(t_S);
  m_v_S  = m_sensor->v_S(t_S);
  m_a_S  = m_sensor->a_S(t_S);

  register_static_dep(m_P_WS);
  register_static_dep(m_v_S);
  register_static_dep(m_a_S);
  register_static_dep(m_sensor->phi_);
}

Eigen::Index DynamicsResidual::dof() const { return 6; }

void DynamicsResidual::eval_impl(
  Eigen::VectorXd & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das) const
{
  const auto & P_WS = std::any_cast<SE3d>(ys.at(m_P_WS.get()));
  const auto & v_S  = std::any_cast<Vec6d>(ys.at(m_v_S.get()));
  const auto & a_S  = std::any_cast<Vec6d>(ys.at(m_a_S.get()));
  const auto & phi  = std::any_cast<VecXd>(ys.at(m_sensor->phi_.get()));

  x = m_sqrt_inf * (a_S - m_sensor->f(m_t_S, P_WS, v_S, phi));
  if (dx_das.has_value()) {
    assert(dys_das.has_value());

    const auto df_dx   = m_sensor->df_dx(m_t_S, P_WS, v_S, phi);
    const auto df_dv   = m_sensor->df_dv(m_t_S, P_WS, v_S, phi);
    const auto df_dphi = m_sensor->df_dphi(m_t_S, P_WS, v_S, phi);

    dx_das->get().set_zero();
    dys_das->get().add_with_chain_rule(dx_das->get(), m_a_S.get(), m_sqrt_inf);
    dys_das->get().add_with_chain_rule(dx_das->get(), m_P_WS.get(), -m_sqrt_inf * df_dx);
    dys_das->get().add_with_chain_rule(dx_das->get(), m_v_S.get(), -m_sqrt_inf * df_dv);
    dys_das->get().add_with_chain_rule(dx_das->get(), m_sensor->phi_.get(), -m_sqrt_inf * df_dphi);
  }
}

}  // namespace smooth::calib
