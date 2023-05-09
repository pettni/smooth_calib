
#pragma once

#include "../constant.hpp"

namespace smooth::calib {

template<LieGroup X>
ConstantExpr<X>::ConstantExpr(const X & x) : m_x(x)
{}

template<LieGroup X>
ConstantExpr<X>::ConstantExpr(X && x) : m_x(std::move(x))
{}

template<LieGroup X>
std::shared_ptr<ConstantExpr<X>> ConstantExpr<X>::Create(const X & x)
{
  return std::shared_ptr<ConstantExpr<X>>(new ConstantExpr<X>(x));
}

template<LieGroup X>
std::shared_ptr<ConstantExpr<X>> ConstantExpr<X>::CreateIdentity(Eigen::Index dof)
{
  return Create(::smooth::Identity<X>(dof < 0 ? Dof<X> : dof));
}

template<LieGroup X>
Eigen::Index ConstantExpr<X>::dof() const
{
  return ::smooth::dof(m_x);
}

template<LieGroup X>
void ConstantExpr<X>::eval_impl(X & x, MaybeRef<Der> dx_das, const ValueMap &, MaybeRef<const DerivativeMap>) const
{
  x = m_x;
  if (dx_das.has_value()) { dx_das->get().clear(); }
}
}  // namespace smooth::calib
