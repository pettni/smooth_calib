#pragma once

#include <fmt/format.h>

#include "../../utils.hpp"
#include "../functional.hpp"

namespace smooth::calib {

template<LieGroup X, typename ArgTuple>
  requires(Dof<X> > 0)
FunctionalExpr<X, ArgTuple>::FunctionalExpr(auto && f, auto &&... deps)
  requires(std::convertible_to<std::decay_t<decltype(deps)>, std::shared_ptr<const ExprBase>> && ...)
    : m_f(std::forward<decltype(f)>(f)), m_deps{std::forward<decltype(deps)>(deps)...}
{
  if (m_deps.size() != NArgs) {
    throw std::runtime_error(fmt::format("FunctionalExpr(): expected {} expr, got {}", NArgs, m_deps.size()));
  }
  for (const auto & dep : m_deps) { this->register_static_dep(dep); }
}

template<LieGroup X, typename ArgTuple>
  requires(Dof<X> > 0)
std::shared_ptr<FunctionalExpr<X, ArgTuple>> FunctionalExpr<X, ArgTuple>::Create(auto && f, auto &&... deps)
{
  return std::shared_ptr<FunctionalExpr<X, ArgTuple>>(
    new FunctionalExpr<X, ArgTuple>(std::forward<decltype(f)>(f), std::forward<decltype(deps)>(deps)...));
}

template<LieGroup X, typename ArgTuple>
  requires(Dof<X> > 0)
void FunctionalExpr<X, ArgTuple>::eval_impl(
  X & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das) const
{
  const auto ys_vals = [&]<std::size_t... Is>(std::index_sequence<Is...>) {
    return std::forward_as_tuple(
      std::any_cast<const std::tuple_element_t<Is, ArgTuple> &>(ys.at(this->static_deps()[Is]))...);
  }(std::make_index_sequence<NArgs>());

  if (!dx_das.has_value() || !dys_das.has_value()) {
    std::invoke(m_f, x, ys_vals, std::nullopt);
  } else {
    std::invoke(m_f, x, ys_vals, m_dx_dys);
    auto dx_dys_view = m_dx_dys | std::views::transform(std::identity{});  // why?
    product_rule(dx_das.value().get(), utils::zip(this->static_deps(), dx_dys_view), dys_das.value().get());
  }
}

}  // namespace smooth::calib
