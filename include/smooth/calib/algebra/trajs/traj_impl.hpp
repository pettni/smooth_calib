// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include <fmt/format.h>

#include "smooth/calib/algebra/exprs/constant_impl.hpp"
#include "traj.hpp"

namespace smooth::calib {

template<LieGroup X>
Traj<X>::Traj() = default;

template<LieGroup X>
std::shared_ptr<const Expr<X>> Traj<X>::x(std::shared_ptr<const Expr<double>> t) const
{
  const auto * key = t.get();
  if (!m_xcache.contains(key)) { m_xcache[key] = this->x_impl(std::move(t)); }
  return m_xcache.at(key);
}

template<LieGroup X>
std::shared_ptr<const Expr<Tangent<X>>> Traj<X>::v(std::shared_ptr<const Expr<double>> t) const
{
  const auto * key = t.get();
  if (!m_vcache.contains(key)) { m_vcache[key] = this->v_impl(std::move(t)); }
  return m_vcache.at(key);
}

template<LieGroup X>
std::shared_ptr<const Expr<Tangent<X>>> Traj<X>::a(std::shared_ptr<const Expr<double>> t) const
{
  const auto * key = t.get();
  if (!m_acache.contains(key)) { m_acache[key] = this->a_impl(std::move(t)); }
  return m_acache.at(key);
}

template<LieGroup X>
std::shared_ptr<const Expr<Tangent<X>>> Traj<X>::j(std::shared_ptr<const Expr<double>> t) const
{
  const auto * key = t.get();
  if (!m_jcache.contains(key)) { m_jcache[key] = this->j_impl(std::move(t)); }
  return m_jcache.at(key);
}

template<LieGroup X>
std::shared_ptr<const Expr<double>> Traj<X>::make_t_expr(double t) const
{
  if (!m_txprs.contains(t)) {
    auto ret = ConstantExpr<double>::Create(t);
    ret->set_name(fmt::format("t={}", t));
    m_txprs[t] = ret;
  }
  return m_txprs.at(t);
}

template<LieGroup X>
std::shared_ptr<const Expr<X>> Traj<X>::x_const(double t) const
{
  return this->x(make_t_expr(t));
}

template<LieGroup X>
std::shared_ptr<const Expr<Tangent<X>>> Traj<X>::v_const(double t) const
{
  return this->v(make_t_expr(t));
}

template<LieGroup X>
std::shared_ptr<const Expr<Tangent<X>>> Traj<X>::a_const(double t) const
{
  return this->a(make_t_expr(t));
}

template<LieGroup X>
std::shared_ptr<const Expr<Tangent<X>>> Traj<X>::j_const(double t) const
{
  return this->j(make_t_expr(t));
}

}  // namespace smooth::calib
