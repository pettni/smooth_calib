// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

// clang-format off
#include "../constant_var.hpp"
// clang-format on

namespace smooth::calib {

template<LieGroup X>
ConstantVar<X>::ConstantVar()
{}

template<LieGroup X>
std::pair<double, double> ConstantVar<X>::tlim() const
{
  return {
    -std::numeric_limits<double>::infinity(),
    std::numeric_limits<double>::infinity(),
  };
}

template<LieGroup X>
X ConstantVar<X>::eval_x(const VarMap & vm, double, MaybeTangent v, MaybeTangent a, MaybeTangent j) const
{
  if (v.has_value()) { v->setZero(); }
  if (a.has_value()) { a->setZero(); }
  if (j.has_value()) { j->setZero(); }
  return std::get<X>(vm.at(&m_var));
}

template<LieGroup X>
typename ConstantVar<X>::TrajectoryDer
ConstantVar<X>::eval_dx_dxs(const VarMap &, double, MaybeTrajectoryDer dv_dxs, MaybeTrajectoryDer da_dxs) const
{
  if (dv_dxs.has_value()) { dv_dxs->setZero(); }
  if (da_dxs.has_value()) { da_dxs->setZero(); }
  return TrajectoryDer::Identity(Dof<X>, Dof<X>);
}

template<LieGroup X>
std::vector<const VarBase *> ConstantVar<X>::underlying_vars() const
{
  return {&m_var};
}

template<LieGroup X>
std::size_t ConstantVar<X>::underlying_dofs(double) const
{
  return Dof<X>;
}

template<LieGroup X>
std::vector<const VarBase *> ConstantVar<X>::underlying_vars(double) const
{
  return {&m_var};
}

}  // namespace smooth::calib
