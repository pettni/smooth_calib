#pragma once

#include "../traversal.hpp"

namespace smooth::calib {

template<typename X>
X recursive_evaluate(ValueMap & vm, MaybeRef<DerivativeMap> dm, std::shared_ptr<Expr<X>> expr)
{
  return recursive_evaluate(vm, dm, std::static_pointer_cast<const Expr<X>>(expr));
}

template<typename X>
X recursive_evaluate(ValueMap & vm, MaybeRef<DerivativeMap> dm, std::shared_ptr<const Expr<X>> expr)
{
  recursive_evaluate(vm, dm, expr.get());
  return std::any_cast<const X &>(vm.at(expr.get()));
}

}  // namespace smooth::calib
