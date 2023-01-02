// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "kinematic_var.hpp"

namespace smooth::calib {

/**
 * @brief Constant variable defined over [-inf, inf).
 *
 * Represented by a single atomic variable of the same type X.
 */
template<LieGroup X>
class ConstantVar : public KinematicVar<X>
{
public:
  using Base = KinematicVar<X>;

  using MaybeTangent       = typename Base::MaybeTangent;
  using TrajectoryDer      = typename Base::TrajectoryDer;
  using MaybeTrajectoryDer = typename Base::MaybeTrajectoryDer;
  using VarMap             = typename Base::VarMap;

  ConstantVar();

  std::pair<double, double> tlim() const override;
  X eval_x(const VarMap & vm, double t, MaybeTangent v = {}, MaybeTangent a = {}, MaybeTangent j = {}) const override;
  TrajectoryDer eval_dx_dxs(
    const VarMap & vm, double t, MaybeTrajectoryDer dv_dxs = {}, MaybeTrajectoryDer da_dxs = {}) const override;
  std::vector<const VarBase *> underlying_vars() const override;
  std::size_t underlying_dofs(double t) const override;
  std::vector<const VarBase *> underlying_vars(double t) const override;

private:
  Var<X> m_var{};
};

}  // namespace smooth::calib
