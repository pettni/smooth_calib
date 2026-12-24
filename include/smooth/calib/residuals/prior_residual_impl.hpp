// Copyright (C) 2023 Petter Nilsson. MIT License.

#include <ranges>
#include <variant>

#include "prior_residual.hpp"
#include "smooth/calib/algebra/exprs/var_impl.hpp"
#include "smooth/calib/utils.hpp"

namespace smooth::calib {

template<LieGroup X>
PriorResidual<X>::PriorResidual(std::shared_ptr<const Expr<X>> expr, const X & prior, const Eigen::MatrixXd & sqrt_inf)
    : m_expr(std::move(expr)), m_prior(prior), m_sqrt_inf(sqrt_inf)
{
  if (m_expr == nullptr) { throw std::runtime_error("PriorResidual constructed with nullptr!"); }
  register_static_dep(m_expr);
}

template<LieGroup X>
PriorResidual<X>::PriorResidual(std::shared_ptr<const Var<X>> var)
    : PriorResidual(
      std::dynamic_pointer_cast<const Expr<X>>(var),
      var->prior_val(),
      var->prior_std().unaryExpr([](double sigma) { return sigma > 0. ? 1. / sigma : 0.; }).asDiagonal())
{}

template<LieGroup X>
std::vector<std::unique_ptr<Residual>>
PriorResidual<X>::Create(const PriorResidual<X>::Config & config, const Residual::FactoryArg & args)
{
  const auto & expr_ptr = args.exprs.at(config.expr);

  std::vector<std::unique_ptr<Residual>> ret(1);
  if (config.prior.has_value()) {
    if (!config.std.has_value()) { throw std::runtime_error("PriorResidual: Need both prior and std values"); }
    const auto & sigma = config.std.value();
    if (!(sigma.array() > 0.).all()) { throw std::runtime_error("PriorResidual: Expected strictly positive std values"); }
    const auto typed_expr_ptr = dynamic_cast_throw<const Expr<X>>(expr_ptr);
    ret[0] = std::make_unique<PriorResidual>(typed_expr_ptr, config.prior.value(), sigma.cwiseInverse().asDiagonal());
  } else {
    const auto typed_var_ptr = dynamic_cast_throw<const Var<X>>(expr_ptr);
    ret[0]                   = std::make_unique<PriorResidual>(typed_var_ptr);
  }

  return ret;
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
  const auto * val_ptr = m_expr.get();
  const auto val       = ys.at(val_ptr).get<X>();
  const Tangent<X> e   = smooth::rminus<X>(val, m_prior);

  // value
  x = m_sqrt_inf * e;

  if (dx_das.has_value()) {
    assert(dys_das.has_value());
    const TangentMap<X> dx_dval = m_sqrt_inf * dr_expinv<X>(e);
    dx_das.value().get().set_zero();
    dys_das.value().get().add_with_chain_rule(dx_das.value().get(), val_ptr, dx_dval);
  }
}

}  // namespace smooth::calib
