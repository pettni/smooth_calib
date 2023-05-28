#pragma once

#include "../traversal.hpp"

namespace smooth::calib {

template<typename X>
X recursive_evaluate(ValueMap & ys, MaybeRef<DerivativeMap> dys_das, std::shared_ptr<const Expr<X>> expr)
{
  recursive_evaluate(ys, dys_das, expr.get());
  return std::any_cast<const X &>(ys.at(expr.get()));
}

template<typename X>
std::pair<X, Der> recursive_evaluate(std::shared_ptr<const Expr<X>> expr)
{
  const auto [ys, dys_das] = recursive_evaluate(expr.get());
  return {std::any_cast<X>(ys.at(expr.get())), dys_das.at(expr.get())};
}

}  // namespace smooth::calib
