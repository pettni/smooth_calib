// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/variables/kinematic/product_var.hpp"

namespace smooth::calib {

ProductVar::ProductVar(std::shared_ptr<KinematicVar<SE3d>> lhs, std::shared_ptr<KinematicVar<SE3d>> rhs)
    : m_lhs(std::move(lhs)), m_rhs(std::move(rhs))
{}

std::pair<double, double> ProductVar::tlim() const
{
  const auto [tmin1, tmax1] = m_lhs->tlim();
  const auto [tmin2, tmax2] = m_rhs->tlim();

  return {std::max(tmin1, tmin2), std::min(tmax1, tmax2)};
}

SE3d ProductVar::eval_x(const VarMap & vm, double t, MaybeTangent v, MaybeTangent a, MaybeTangent j) const
{
  bool need_j = j.has_value();
  bool need_a = a.has_value() || need_j;
  bool need_v = v.has_value() || need_a;

  SE3d x1, x2;
  Tangent<SE3d> v1, a1, j1, v2, a2, j2;

  if (need_j) {
    x1 = m_lhs->eval_x(vm, t, v1, a1, j1);
    x2 = m_rhs->eval_x(vm, t, v2, a2, j2);
  } else if (need_a) {
    x1 = m_lhs->eval_x(vm, t, v1, a1);
    x2 = m_rhs->eval_x(vm, t, v2, a2);
  } else if (need_v) {
    x1 = m_lhs->eval_x(vm, t, v1);
    x2 = m_rhs->eval_x(vm, t, v2);
  } else {
    x1 = m_lhs->eval_x(vm, t);
    x2 = m_rhs->eval_x(vm, t);
  }

  const TangentMap<SE3d> Ad_x2_inv = x2.inverse().Ad();

  if (v.has_value()) {
    v->noalias() = v2;
    v->noalias() += Ad_x2_inv * v1;
  }
  if (a.has_value()) {
    a->noalias() = a2;
    a->noalias() += Ad_x2_inv * a1;
    a->noalias() += ad<SE3d>(Ad_x2_inv * v1) * v2;
  }
  if (j.has_value()) {
    j->noalias() = j2;
    j->noalias() += Ad_x2_inv * j1;
    j->noalias() += 2 * ad<SE3d>(Ad_x2_inv * a1) * v2;
    j->noalias() += ad<SE3d>(Ad_x2_inv * v1) * a2;
    j->noalias() -= ad<SE3d>(v2) * ad<SE3d>(Ad_x2_inv * v1) * v2;
    // alternative formula: j->noalias() += ad<SE3d>(ad<SE3d>(Ad_x2_inv * v1) * v2) * v2;
  }

  return x1 * x2;
}

typename ProductVar::TrajectoryDer
ProductVar::eval_dx_dxs(const VarMap & vm, double t, MaybeTrajectoryDer dv_dxs, MaybeTrajectoryDer da_dxs) const
{
  bool need_a = da_dxs.has_value();
  bool need_v = dv_dxs.has_value() || need_a;

  TrajectoryDer dx1_dxs, dx2_dxs;

  SE3d x2;
  Tangent<SE3d> v1, a1, v2;

  const auto dof1 = m_lhs->underlying_dofs(t);
  const auto dof2 = m_rhs->underlying_dofs(t);

  TrajectoryDer dv1_dxs(6, dof1), da1_dxs(6, dof1);
  TrajectoryDer dv2_dxs(6, dof2), da2_dxs(6, dof2);

  if (need_a) {
    dx1_dxs = m_lhs->eval_dx_dxs(vm, t, dv1_dxs, da1_dxs);
    dx2_dxs = m_rhs->eval_dx_dxs(vm, t, dv2_dxs, da2_dxs);
    m_lhs->eval_x(vm, t, v1, a1);
    x2 = m_rhs->eval_x(vm, t, v2);
  } else if (need_v) {
    dx1_dxs = m_lhs->eval_dx_dxs(vm, t, dv1_dxs);
    dx2_dxs = m_rhs->eval_dx_dxs(vm, t, dv2_dxs);
    m_lhs->eval_x(vm, t, v1);
    x2 = m_rhs->eval_x(vm, t);
  } else {
    dx1_dxs = m_lhs->eval_dx_dxs(vm, t);
    dx2_dxs = m_rhs->eval_dx_dxs(vm, t);
    x2      = m_rhs->eval_x(vm, t);
  }

  const TangentMap<SE3d> Ad_x2_inv = x2.inverse().Ad();

  if (dv_dxs.has_value()) {
    dv_dxs->leftCols(dof1).noalias()  = Ad_x2_inv * dv1_dxs;
    dv_dxs->rightCols(dof2).noalias() = dv2_dxs + ad<SE3d>(Ad_x2_inv * v1) * dx2_dxs;
  }
  if (da_dxs.has_value()) {
    da_dxs->leftCols(dof1).noalias() = Ad_x2_inv * (da1_dxs - ad<SE3d>(x2.Ad() * v2) * dv1_dxs);
    da_dxs->rightCols(dof2).setZero();
    da_dxs->rightCols(dof2).noalias() += da2_dxs;
    da_dxs->rightCols(dof2).noalias() += ad<SE3d>(Ad_x2_inv * v1) * dv2_dxs;
    da_dxs->rightCols(dof2).noalias() += (ad<SE3d>(Ad_x2_inv * a1) - ad<SE3d>(v2) * ad<SE3d>(Ad_x2_inv * v1)) * dx2_dxs;
  }

  TrajectoryDer ret(6, dof1 + dof2);
  ret.leftCols(dof1).noalias()  = Ad_x2_inv * dx1_dxs;
  ret.rightCols(dof2).noalias() = dx2_dxs;
  return ret;
}

std::vector<const VarBase *> ProductVar::underlying_vars() const
{
  const auto lhsvar = m_lhs->underlying_vars();
  const auto rhsvar = m_rhs->underlying_vars();

  std::vector<const VarBase *> ret;
  std::copy(lhsvar.begin(), lhsvar.end(), std::back_inserter(ret));
  std::copy(rhsvar.begin(), rhsvar.end(), std::back_inserter(ret));
  return ret;
}

std::size_t ProductVar::underlying_dofs(double t) const
{
  return m_lhs->underlying_dofs(t) + m_rhs->underlying_dofs(t);
}

std::vector<const VarBase *> ProductVar::underlying_vars(double t) const
{
  const auto lhsvar = m_lhs->underlying_vars(t);
  const auto rhsvar = m_rhs->underlying_vars(t);

  std::vector<const VarBase *> ret;
  std::copy(lhsvar.begin(), lhsvar.end(), std::back_inserter(ret));
  std::copy(rhsvar.begin(), rhsvar.end(), std::back_inserter(ret));
  return ret;
}

}  // namespace smooth::calib
