// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include "../traj.hpp"
#include "smooth/calib/VAR2/exprs/constant.hpp"

namespace smooth::calib {

template<LieGroup X>
static inline auto ZeroExpr = []() -> std::shared_ptr<const Expr<X>> {
  auto ret = ConstantExpr<Tangent<X>>::CreateIdentity();
  ret->set_name("zero");
  return ret;
}();

template<LieGroup X>
Traj<X>::Traj() = default;

template<LieGroup X>
Traj<X>::~Traj() = default;

template<LieGroup X>
std::shared_ptr<const Expr<X>> Traj<X>::x_const(double t) const
{
  return this->x(ConstantExpr<double>::Create(t));
}
template<LieGroup X>
std::shared_ptr<const Expr<X>> Traj<X>::v_const(double t) const
{
  return this->v(ConstantExpr<double>::Create(t));
}
template<LieGroup X>
std::shared_ptr<const Expr<X>> Traj<X>::a_const(double t) const
{
  return this->a(ConstantExpr<double>::Create(t));
}
template<LieGroup X>
std::shared_ptr<const Expr<X>> Traj<X>::j_const(double t) const
{
  return this->j(ConstantExpr<double>::Create(t));
}

template<LieGroup X>
void Traj<X>::set_name(std::string_view name)
{
  m_name = name;
}

template<LieGroup X>
std::string Traj<X>::name() const
{
  if (m_name.has_value()) {
    return *m_name;
  } else {
    return std::to_string(reinterpret_cast<uintptr_t>(this));
  }
}

}  // namespace smooth::calib
