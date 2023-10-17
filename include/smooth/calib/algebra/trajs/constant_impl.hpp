#pragma once

#include <fmt/format.h>

#include "constant.hpp"
#include "smooth/calib/algebra/exprs/constant_impl.hpp"

namespace smooth::calib {

template<LieGroup X>
ConstantTraj<X>::ConstantTraj(const ConstantTrajConfig & cfg, const TrajBase::FactoryArg & args)
{
  auto expr_ptr       = args.exprs.at(cfg.expr);
  auto typed_expr_ptr = std::dynamic_pointer_cast<const Expr<X>>(expr_ptr);
  if (typed_expr_ptr == nullptr) {
    throw std::runtime_error(fmt::format("Wrong type of expression '{}', expected Expr<X>", cfg.expr));
  }

  expr_ = typed_expr_ptr;
  if (cfg.name.has_value()) { this->set_name(cfg.name.value()); }
}

template<LieGroup X>
ConstantTraj<X>::ConstantTraj(std::shared_ptr<const Expr<X>> expr) : expr_(std::move(expr))
{
  this->set_name(fmt::format("{}_t", expr_->name()));
}

template<LieGroup X>
std::shared_ptr<ConstantTraj<X>> ConstantTraj<X>::CreateFromExpr(std::shared_ptr<const Expr<X>> expr)
{
  return std::shared_ptr<ConstantTraj<X>>(new ConstantTraj<X>(std::move(expr)));
}

template<LieGroup X>
std::shared_ptr<ConstantTraj<X>> ConstantTraj<X>::CreateFromVal(const X & x)
{
  const auto dof = ::smooth::dof(x);
  if (::smooth::isApprox(x, smooth::Identity<X>(dof))) { return CreateFromExpr(gIdentityExpr<X>(dof)); }
  return CreateFromExpr(ConstantExpr<X>::Create(x));
}

template<LieGroup X>

Eigen::Index ConstantTraj<X>::dof() const
{
  return expr_->dof();
}

template<LieGroup X>
std::pair<double, double> ConstantTraj<X>::tlim() const
{
  constexpr auto inf = std::numeric_limits<double>::infinity();
  return {-inf, inf};
};

template<LieGroup X>
std::shared_ptr<const Expr<X>> ConstantTraj<X>::x_impl(std::shared_ptr<const Expr<double>>) const
{
  return expr_;
};

template<LieGroup X>
std::shared_ptr<const Expr<Tangent<X>>> ConstantTraj<X>::v_impl(std::shared_ptr<const Expr<double>>) const
{
  return gIdentityExpr<Tangent<X>>(expr_->dof());
};

template<LieGroup X>
std::shared_ptr<const Expr<Tangent<X>>> ConstantTraj<X>::a_impl(std::shared_ptr<const Expr<double>>) const
{
  return gIdentityExpr<Tangent<X>>(expr_->dof());
};

template<LieGroup X>
std::shared_ptr<const Expr<Tangent<X>>> ConstantTraj<X>::j_impl(std::shared_ptr<const Expr<double>>) const
{
  return gIdentityExpr<Tangent<X>>(expr_->dof());
};

}  // namespace smooth::calib
