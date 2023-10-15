// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include <fmt/format.h>

#include "smooth/calib/algebra/exprs/constant_impl.hpp"
#include "traj.hpp"

namespace smooth::calib {

template<LieGroup X>
Traj<X>::Traj() = default;

inline std::shared_ptr<Expr<double>> make_t_expr(double t)
{
  auto ret = ConstantExpr<double>::Create(t);
  ret->set_name(fmt::format("t={}", t));
  return ret;
}

template<LieGroup X>
std::shared_ptr<const Expr<X>> Traj<X>::x_const(double t) const
{
  return this->x(make_t_expr(t));
}

template<LieGroup X>
std::shared_ptr<const Expr<Tangent<X>>> Traj<X>::v_const(double t) const
{
  return this->v(make_t_expr(t));
}

template<LieGroup X>
std::shared_ptr<const Expr<Tangent<X>>> Traj<X>::a_const(double t) const
{
  return this->a(make_t_expr(t));
}

template<LieGroup X>
std::shared_ptr<const Expr<Tangent<X>>> Traj<X>::j_const(double t) const
{
  return this->j(make_t_expr(t));
}

}  // namespace smooth::calib
