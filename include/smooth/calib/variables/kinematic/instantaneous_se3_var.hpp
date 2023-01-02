// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include <smooth/se_k_3.hpp>

#include "kinematic_var.hpp"

namespace smooth::calib {

/**
 * @brief Momentary KinematicVar<SE3d> constructed from a SE_3_3.
 *
 * Defined on a singleton time interval.
 *
 * Represented by three atomic variables of types {SE_3(3), Vec3, Vec3}.
 *
 * Does not model jerk--it is equal to zero.
 */
class InstantaneousSE3Var : public KinematicVar<SE3d>
{
public:
  using Base = KinematicVar<SE3d>;

  using MaybeTangent       = typename Base::MaybeTangent;
  using TrajectoryDer      = typename Base::TrajectoryDer;
  using MaybeTrajectoryDer = typename Base::MaybeTrajectoryDer;
  using VarMap             = typename Base::VarMap;

  InstantaneousSE3Var(double t);

  std::pair<double, double> tlim() const override;
  SE3d
  eval_x(const VarMap & vm, double t, MaybeTangent v = {}, MaybeTangent a = {}, MaybeTangent j = {}) const override;
  TrajectoryDer eval_dx_dxs(
    const VarMap & vm, double t, MaybeTrajectoryDer dv_dxs = {}, MaybeTrajectoryDer da_dxs = {}) const override;
  std::vector<const VarBase *> underlying_vars() const override;
  std::size_t underlying_dofs(double t) const override;
  std::vector<const VarBase *> underlying_vars(double t) const override;

private:
  double m_t{};           // time of definition
  Var<SE_3_3d> m_se33{};  // prot, plin, vlin [world frame], alin [world frame]
  Var<Vec3d> m_vrot{};    // vrot [body frame]
  Var<Vec3d> m_arot{};    // arot [body frame]
};

}  // namespace smooth::calib
