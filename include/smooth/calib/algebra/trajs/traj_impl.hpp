// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include <fmt/format.h>

#include "smooth/calib/algebra/exprs/constant_impl.hpp"
#include "traj.hpp"

namespace smooth::calib {

template<LieGroup X>
Traj<X>::Traj() = default;

template<LieGroup X>
void Traj<X>::prune_cache() const
{
  if (m_exprs.size() + m_constants.size() < m_next_prune) { return; }

  const auto unused = [](const auto & item) {
    const auto & e = item.second;
    return e.time.expired() || (e.x.expired() && e.v.expired() && e.a.expired() && e.j.expired());
  };
  std::erase_if(m_exprs, unused);
  std::erase_if(m_constants, [](const auto & item) { return item.second.expired(); });
  // Amortize cleanup as the live graph grows.
  m_next_prune = 2 * (m_exprs.size() + m_constants.size()) + 64;
}

template<LieGroup X>
auto Traj<X>::entry(const std::shared_ptr<const Expr<double>> & t) const -> Entry &
{
  prune_cache();
  auto & e = m_exprs[t.get()];
  // A new timestamp can reuse the address of a destroyed expression.
  if (e.time.expired()) {
    e = {};
    e.time = t;
  }
  return e;
}

template<LieGroup X>
std::shared_ptr<const Expr<double>> Traj<X>::make_t_expr(double t) const
{
  auto & cached = m_constants[t];
  if (auto time = cached.lock()) { return time; }
  auto time = ConstantExpr<double>::Create(t);
  time->set_name(fmt::format("t={}", t));
  cached = time;
  return time;
}

template<LieGroup X>
std::shared_ptr<const Expr<X>> Traj<X>::x(std::shared_ptr<const Expr<double>> t) const
{
  auto & cached = entry(t).x;
  if (auto result = cached.lock()) { return result; }
  auto result = this->x_impl(std::move(t));
  cached      = result;
  return result;
}

template<LieGroup X>
std::shared_ptr<const Expr<Tangent<X>>> Traj<X>::v(std::shared_ptr<const Expr<double>> t) const
{
  auto & cached = entry(t).v;
  if (auto result = cached.lock()) { return result; }
  auto result = this->v_impl(std::move(t));
  cached      = result;
  return result;
}

template<LieGroup X>
std::shared_ptr<const Expr<Tangent<X>>> Traj<X>::a(std::shared_ptr<const Expr<double>> t) const
{
  auto & cached = entry(t).a;
  if (auto result = cached.lock()) { return result; }
  auto result = this->a_impl(std::move(t));
  cached      = result;
  return result;
}

template<LieGroup X>
std::shared_ptr<const Expr<Tangent<X>>> Traj<X>::j(std::shared_ptr<const Expr<double>> t) const
{
  auto & cached = entry(t).j;
  if (auto result = cached.lock()) { return result; }
  auto result = this->j_impl(std::move(t));
  cached      = result;
  return result;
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
