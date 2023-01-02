// Copyright (C) 2023 Petter Nilsson. MIT License.

#include "smooth/calib/variables/kinematic/instantaneous_se3_var.hpp"

#include <fmt/format.h>

namespace smooth::calib {
InstantaneousSE3Var::InstantaneousSE3Var(double t)
    : Base(), m_t(t), m_se33(SE_3_3d::Identity(), Tangent<SE_3_3d>::Ones()),
      m_vrot(Default<Vec3d>(), Tangent<Vec3d>::Ones()), m_arot(Default<Vec3d>(), Tangent<Vec3d>::Ones())
{}

std::pair<double, double> InstantaneousSE3Var::tlim() const { return {m_t, m_t}; }

SE3d InstantaneousSE3Var::eval_x(const VarMap & vm, double t, MaybeTangent v, MaybeTangent a, MaybeTangent j) const
{
  if (t != m_t) { throw std::invalid_argument(fmt::format("Momentary val: {}!={}", t, m_t)); }

  const auto se33_val = std::get<SE_3_3d>(vm.at(&m_se33));
  const auto vrot_B   = std::get<Vec3d>(vm.at(&m_vrot));
  const auto arot_B   = std::get<Vec3d>(vm.at(&m_arot));

  const Vec3d vlin_W = se33_val.r3<1>();
  const Vec3d alin_W = se33_val.r3<2>();

  const SE3d P_WB{se33_val.so3(), se33_val.r3<0>()};
  const SO3d R_BW = se33_val.so3().inverse();

  if (v.has_value()) {
    v->head<3>() = R_BW * vlin_W;
    v->tail<3>() = vrot_B;
  }
  if (a.has_value()) {
    a->head<3>() = R_BW * alin_W;
    a->tail<3>() = arot_B;
  }
  if (j.has_value()) { j->setZero(); }

  return P_WB;
}

typename InstantaneousSE3Var::TrajectoryDer InstantaneousSE3Var::eval_dx_dxs(
  const VarMap & vm, double t, MaybeTrajectoryDer dv_dxs, MaybeTrajectoryDer da_dxs) const
{
  if (t != m_t) { throw std::invalid_argument(fmt::format("Momentary val: {}!={}", t, m_t)); }

  const auto se33_val = std::get<SE_3_3d>(vm.at(&m_se33));
  const SO3d R_WB     = se33_val.so3();
  const SO3d R_BW     = R_WB.inverse();
  const Vec3d vlin_W  = se33_val.r3<1>();
  const Vec3d alin_W  = se33_val.r3<2>();

  if (dv_dxs.has_value()) {
    dv_dxs->setZero();
    dv_dxs->block(0, 3, 3, 3).setIdentity();                          // dvlin/dvlin
    dv_dxs->block(0, 9, 3, 3) = -R_BW.dr_action(vlin_W) * R_WB.Ad();  // dvlin/drot
    dv_dxs->block(3, 12, 3, 3).setIdentity();                         // dvrot/dvrot
  }
  if (da_dxs.has_value()) {
    da_dxs->setZero();
    da_dxs->block(0, 6, 3, 3).setIdentity();                          // dalin/dalin
    da_dxs->block(0, 9, 3, 3) = -R_BW.dr_action(alin_W) * R_WB.Ad();  // dalin/drot
    da_dxs->block(3, 15, 3, 3).setIdentity();                         // darot/darot
  }

  InstantaneousSE3Var::TrajectoryDer ret = InstantaneousSE3Var::TrajectoryDer::Zero(6, 18);
  ret.block(0, 0, 3, 3).setIdentity();  // dlin/dlin
  ret.block(3, 9, 3, 3).setIdentity();  // drot/drot
  return ret;
}

std::vector<const VarBase *> InstantaneousSE3Var::underlying_vars() const { return {&m_se33, &m_vrot, &m_arot}; }

std::size_t InstantaneousSE3Var::underlying_dofs(double) const { return 18; }

std::vector<const VarBase *> InstantaneousSE3Var::underlying_vars(double) const { return underlying_vars(); }

}  // namespace smooth::calib
