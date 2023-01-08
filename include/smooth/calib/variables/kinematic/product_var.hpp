// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include "kinematic_var.hpp"

namespace smooth::calib {

/**
 * @brief ProductVar constructed from two KinematicVar<SE3d>.
 */
class ProductVar : public KinematicVar<SE3d>
{
public:
  using Base = KinematicVar<SE3d>;

  using MaybeTangent       = typename Base::MaybeTangent;
  using TrajectoryDer      = typename Base::TrajectoryDer;
  using MaybeTrajectoryDer = typename Base::MaybeTrajectoryDer;
  using VarMap             = typename Base::VarMap;

  ProductVar(std::shared_ptr<KinematicVar<SE3d>> lhs, std::shared_ptr<KinematicVar<SE3d>> rhs);

  std::pair<double, double> tlim() const override;
  SE3d
  eval_x(const VarMap & vm, double t, MaybeTangent v = {}, MaybeTangent a = {}, MaybeTangent j = {}) const override;
  TrajectoryDer eval_dx_dxs(
    const VarMap & vm, double t, MaybeTrajectoryDer dv_dxs = {}, MaybeTrajectoryDer da_dxs = {}) const override;
  std::vector<const VarBase *> underlying_vars() const override;
  std::size_t underlying_dofs(double t) const override;
  std::vector<const VarBase *> underlying_vars(double t) const override;

private:
  std::shared_ptr<KinematicVar<SE3d>> m_lhs;
  std::shared_ptr<KinematicVar<SE3d>> m_rhs;
};

}  // namespace smooth::calib
