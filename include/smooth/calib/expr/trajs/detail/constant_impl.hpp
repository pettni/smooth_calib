#pragma once

#include <fmt/format.h>

#include "../constant.hpp"

namespace smooth::calib {
template<LieGroup X>
ConstantTraj<X>::ConstantTraj(std::shared_ptr<const Expr<X>> expr) : m_expr(std::move(expr))
{
  this->set_name(fmt::format("{}_t", m_expr->name()));
}

template<LieGroup X>
std::shared_ptr<ConstantTraj<X>> ConstantTraj<X>::CreateFromExpr(std::shared_ptr<const Expr<X>> expr)
{
  return std::shared_ptr<ConstantTraj<X>>(new ConstantTraj<X>(std::move(expr)));
}

template<LieGroup X>
std::shared_ptr<ConstantTraj<X>> ConstantTraj<X>::CreateFromVal(const X & x)
{
  if (x == smooth::Identity<X>()) { return CreateFromExpr(IdentityExpr<X>); }
  return CreateFromExpr(ConstantExpr<X>::Create(x));
}

template<LieGroup X>
std::pair<double, double> ConstantTraj<X>::tlim() const
{
  constexpr auto inf = std::numeric_limits<double>::infinity();
  return {-inf, inf};
};

template<LieGroup X>
std::shared_ptr<const Expr<X>> ConstantTraj<X>::x(std::shared_ptr<const Expr<double>>) const
{
  return m_expr;
};

template<LieGroup X>
std::shared_ptr<const Expr<Tangent<X>>> ConstantTraj<X>::v(std::shared_ptr<const Expr<double>>) const
{
  return IdentityExpr<Tangent<X>>;
};

template<LieGroup X>
std::shared_ptr<const Expr<Tangent<X>>> ConstantTraj<X>::a(std::shared_ptr<const Expr<double>>) const
{
  return IdentityExpr<Tangent<X>>;
};

template<LieGroup X>
std::shared_ptr<const Expr<Tangent<X>>> ConstantTraj<X>::j(std::shared_ptr<const Expr<double>>) const
{
  return IdentityExpr<Tangent<X>>;
};

}  // namespace smooth::calib
