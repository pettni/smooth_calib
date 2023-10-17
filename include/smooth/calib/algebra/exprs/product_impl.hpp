// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include "product.hpp"

namespace smooth::calib {

template<LieGroup X>
ProductExpr<X>::ProductExpr(std::shared_ptr<const Expr<X>> lhs, std::shared_ptr<const Expr<X>> rhs)
    : m_lhs(std::move(lhs)), m_rhs(std::move(rhs))
{
  if (m_lhs->dof() != m_rhs->dof()) { throw std::runtime_error("Product requires equal dof's"); }

  this->register_static_dep(m_lhs);
  this->register_static_dep(m_rhs);
}

template<LieGroup X>
ProductExpr<X>::ProductExpr(const ProductExprConfig & config, const ExprBase::FactoryArg & arg)
    : ProductExpr(
      std::dynamic_pointer_cast<const Expr<X>>(arg.exprs.at(config.lhs)),
      std::dynamic_pointer_cast<const Expr<X>>(arg.exprs.at(config.rhs)))
{}

template<LieGroup X>
std::shared_ptr<ProductExpr<X>>
ProductExpr<X>::Create(std::shared_ptr<const Expr<X>> lhs, std::shared_ptr<const Expr<X>> rhs)
{
  return std::shared_ptr<ProductExpr<X>>(new ProductExpr<X>(std::move(lhs), std::move(rhs)));
}

template<LieGroup X>
Eigen::Index ProductExpr<X>::dof() const
{
  return m_lhs->dof();
}

template<LieGroup X>
void ProductExpr<X>::eval_impl(
  X & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das) const
{
  const auto * lhs_ptr = m_lhs.get();
  const auto * rhs_ptr = m_rhs.get();

  const auto & x1 = ys.at(lhs_ptr).template get<X>();
  const auto & x2 = ys.at(rhs_ptr).template get<X>();

  x = ::smooth::composition(x1, x2);

  if (dx_das.has_value()) {
    dx_das.value().get().set_zero();
    dys_das.value().get().add_with_chain_rule(dx_das.value().get(), lhs_ptr, Ad(inverse(x2)));
    dys_das.value().get().add_with_chain_rule(
      dx_das.value().get(), rhs_ptr, Eigen::MatrixXd::Identity(this->dof(), this->dof()));
  }
}

}  // namespace smooth::calib
