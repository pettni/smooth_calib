// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <ranges>
#include <variant>

#include "../../expr/utils.hpp"
#include "../../expr/var.hpp"
#include "../prior_residual.hpp"

namespace smooth::calib {

template<LieGroup X>
PriorResidual<X>::PriorResidual(std::shared_ptr<const Expr<X>> expr, const X & prior, const Eigen::MatrixXd & sqrt_inf)
    : m_expr(std::move(expr)), m_prior(prior), m_sqrt_inf(sqrt_inf)
{
  if (m_expr == nullptr) { throw std::runtime_error("PriorResidual constructed with nullptr!"); }
}

template<LieGroup X>
PriorResidual<X>::PriorResidual(std::shared_ptr<const Var<X>> var)
    : PriorResidual(
      std::dynamic_pointer_cast<const Expr<X>>(var), var->prior_val(), var->prior_std().cwiseInverse().asDiagonal())
{}

template<LieGroup X>
std::span<const ExprBase * const> PriorResidual<X>::static_deps() const
{
  return std::ranges::single_view{m_expr.get()};
}

template<LieGroup X>
Eigen::Index PriorResidual<X>::dof() const
{
  return m_expr->dof();
}

template<LieGroup X>
void PriorResidual<X>::eval_impl(
  Eigen::VectorXd & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das) const
{
  const auto val_ptr = m_expr.get();
  const auto val     = std::any_cast<X>(ys.at(val_ptr));

  const Tangent<X> e = smooth::rminus<X>(val, m_prior);

  // value
  x = m_sqrt_inf * e;

  if (dx_das.has_value() && dys_das.has_value()) {
    // derivative
    const TangentMap<X> dx_dval = m_sqrt_inf * dr_expinv<X>(e);
    product_rule(dx_das.value().get(), std::ranges::single_view{std::pair{val_ptr, dx_dval}}, dys_das.value().get());
  }
}

}  // namespace smooth::calib
