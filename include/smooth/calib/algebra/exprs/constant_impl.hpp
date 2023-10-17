// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include "constant.hpp"

namespace smooth::calib {

template<LieGroup X>
ConstantExpr<X>::ConstantExpr(const X & x) : x_(x)
{}

template<LieGroup X>
ConstantExpr<X>::ConstantExpr(const X & x, const ExprBase::FactoryArg &) : x_(x)
{}

template<LieGroup X>
ConstantExpr<X>::ConstantExpr(X && x) : x_(std::move(x))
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
  return ::smooth::dof(x_);
}

template<LieGroup X>
void ConstantExpr<X>::eval_impl(X & x, MaybeRef<Der> dx_das, const ValueMap &, MaybeRef<const DerivativeMap>) const
{
  x = x_;
  if (dx_das.has_value()) { dx_das->get().clear(); }
}

template<LieGroup X>
std::shared_ptr<const Expr<X>> gIdentityExpr(Eigen::Index dof)
{
  static auto ret = ConstantExpr<X>::CreateIdentity(dof);
  ret->set_name("global_identity");
  return ret;
}

}  // namespace smooth::calib
