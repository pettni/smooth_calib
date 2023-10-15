// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include "traversal.hpp"

namespace smooth::calib {

template<typename X>
X evaluate(const Expr<X> & expr, MaybeRef<ValueMap> ys)
{
  return evaluate(static_cast<const ExprBase &>(expr), ys).get<X>();
}

template<typename X>
std::pair<X, Der> evaluate_der(const Expr<X> & expr, MaybeRef<ValueMap> ys)
{
  auto [any, der] = evaluate_der(static_cast<const ExprBase &>(expr), ys);
  return {std::move(any.get<X>()), std::move(der)};
}

}  // namespace smooth::calib
