#pragma once

#include "../traversal.hpp"

namespace smooth::calib {

template<typename X>
X evaluate(const Expr<X> & expr, MaybeRef<ValueMap> ys)
{
  return std::any_cast<X>(evaluate(static_cast<const ExprBase &>(expr), ys));
}

template<typename X>
std::pair<X, Der> evaluate_der(const Expr<X> & expr, MaybeRef<ValueMap> ys)
{
  auto [any, der] = evaluate_der(static_cast<const ExprBase &>(expr), ys);
  return {std::any_cast<X>(std::move(any)), std::move(der)};
}

}  // namespace smooth::calib
