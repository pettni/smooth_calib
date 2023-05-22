#pragma once

#include <any>

#include <fmt/format.h>

#include "../expr.hpp"

namespace smooth::calib {

template<LieGroup X>
X Expr<X>::operator()(const ValueMap & ys) const
{
  X x;
  eval(x, ys);
  return x;
}

template<LieGroup X>
std::pair<X, Der> Expr<X>::operator()(const ValueMap & ys, const DerivativeMap & dys_das) const
{
  X x;
  Der dx_das;
  eval(x, dx_das, ys, dys_das);
  return {x, dx_das};
}

template<LieGroup X>
void Expr<X>::eval(X & x, const ValueMap & ys) const
{
  eval_impl(x, std::nullopt, ys, std::nullopt);
}

template<LieGroup X>
void Expr<X>::eval(X & x, Der & dx_das, const ValueMap & ys, const DerivativeMap & dys_das) const
{
  eval_impl(x, dx_das, ys, dys_das);
}

template<LieGroup X>
Eigen::Index Expr<X>::dof() const
{
  return ::smooth::Dof<X>;
}

template<LieGroup X>
void Expr<X>::update(ValueMap & ys, MaybeRef<DerivativeMap> dys_das) const
{
  if (this->type() == ExprType::VARIABLE) { throw std::runtime_error("Can't update variable!"); }

  const ExprBase * ptr = this;
  if (!ys.contains(ptr)) { ys.insert({ptr, Identity<X>()}); }
  if (dys_das.has_value() && !dys_das->get().contains(ptr)) { dys_das->get().insert({ptr, Der{}}); }

  if (!dys_das.has_value()) {
    eval_impl(std::any_cast<X &>(ys.at(ptr)), std::nullopt, ys, std::nullopt);
  } else {
    eval_impl(std::any_cast<X &>(ys.at(ptr)), dys_das->get().at(ptr), ys, dys_das);
  }
}

}  // namespace smooth::calib
