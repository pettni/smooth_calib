// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

// clang-format off
#include "../kinematic_var.hpp"
// clang-format on

#include <numeric>

namespace smooth::calib {

template<LieGroup X>
template<int Order>
auto KinematicVar<X>::operator()(const VarMap & vm, double t) const
{
  if constexpr (Order == 0) {
    return eval_x(vm, t, {}, {}, {});
  } else if constexpr (Order == 1) {
    Tangent<X> v;
    X x = eval_x(vm, t, v, {}, {});
    return std::make_tuple(x, v);
  } else if constexpr (Order == 2) {
    Tangent<X> v, a;
    X x = eval_x(vm, t, v, a, {});
    return std::make_tuple(x, v, a);
  } else if constexpr (Order == 3) {
    Tangent<X> v, a, j;
    X x = eval_x(vm, t, v, a, j);
    return std::make_tuple(x, v, a, j);
  } else {
    static_assert(0 <= Order && Order <= 3, "0 <= Order <= 3");
  }
}

template<LieGroup X>
template<int Order>
auto KinematicVar<X>::dx_dxs(const VarMap & vm, double t) const
{
  if constexpr (Order == 0) {
    return eval_dx_dxs(vm, t, {}, {});
  } else if constexpr (Order >= 1) {
    const auto var_dofs = static_cast<Eigen::Index>(underlying_dofs(t));
    if constexpr (Order == 1) {
      TrajectoryDer dv(Dof<X>, var_dofs);
      TrajectoryDer dx = eval_dx_dxs(vm, t, dv, {}, {});
      return std::make_tuple(dx, dv);
    } else if constexpr (Order == 2) {
      TrajectoryDer dv(Dof<X>, var_dofs), da(Dof<X>, var_dofs);
      TrajectoryDer dx = eval_dx_dxs(vm, t, dv, da);
      return std::make_tuple(dx, dv, da);
    }
  } else {
    static_assert(0 <= Order && Order <= 3, "0 <= Order <= 3");
  }
}

}  // namespace smooth::calib
