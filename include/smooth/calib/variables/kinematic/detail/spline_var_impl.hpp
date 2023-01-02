// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

// clang-format off
#include "../spline_var.hpp"
// clang-format on

#include <fmt/format.h>
#include <smooth/polynomial/basis.hpp>
#include <smooth/spline/cumulative_spline.hpp>

#include "smooth/calib/math/utils.hpp"

namespace smooth::calib {

template<std::size_t K>
static constexpr auto Bt_pre = polynomial_cumulative_basis<PolynomialBasis::Bspline, K, double>();

template<std::size_t K>
inline static const Eigen::Map<const Eigen::Matrix<double, K + 1, K + 1, Eigen::RowMajor>>
  Bt = Eigen::Map<const Eigen::Matrix<double, K + 1, K + 1, Eigen::RowMajor>>(Bt_pre<K>[0].data());

template<LieGroup X, std::size_t K>
SplineVar<X, K>::SplineVar() = default;

template<LieGroup X, std::size_t K>
SplineVar<X, K>::SplineVar(double t_min, double t_max, double dt) : m_tmin(t_min), m_dt(dt)
{
  const auto n_knots = static_cast<std::size_t>(K) + static_cast<std::size_t>((t_max + dt - m_tmin) / dt);

  const X prior          = Identity<X>(Dof<X>);
  const Tangent<X> stdev = Eigen::VectorXd::Ones(Dof<X>);

  m_atomic_vars.reserve(n_knots);
  for (auto i = 0u; i < n_knots; ++i) { m_atomic_vars.emplace_back(prior, stdev); }
}

template<LieGroup X, std::size_t K>
std::shared_ptr<SplineVar<X, K>> SplineVar<X, K>::CreateWithKnots(double t_min, double dt, std::size_t n_knots)
{
  std::shared_ptr<SplineVar<X, K>> ret(new SplineVar<X, K>());
  ret->m_tmin = t_min;
  ret->m_dt   = dt;

  const X prior          = Identity<X>(Dof<X>);
  const Tangent<X> stdev = Eigen::VectorXd::Ones(Dof<X>);

  ret->m_atomic_vars.reserve(n_knots);
  for (auto i = 0u; i < n_knots; ++i) { ret->m_atomic_vars.emplace_back(prior, stdev); }
  return ret;
}

template<LieGroup X, std::size_t K>
std::size_t SplineVar<X, K>::n_knots() const
{
  return m_atomic_vars.size();
}

template<LieGroup X, std::size_t K>
std::pair<double, double> SplineVar<X, K>::tlim() const
{
  return {m_tmin, m_tmin + m_dt * static_cast<double>(n_knots() - K)};
}

template<LieGroup X, std::size_t K>
void SplineVar<X, K>::initialize(const std::function<X(double)> & prior_trajectory)
{
  for (auto i = 0u; i < m_atomic_vars.size(); ++i) {
    const auto i_u                  = static_cast<int64_t>(i) - K / 2;
    const double t_i                = m_tmin + m_dt * static_cast<double>(i_u);
    m_atomic_vars.at(i).prior_val() = prior_trajectory(t_i);
  }
}

template<LieGroup X, std::size_t K>
X SplineVar<X, K>::eval_x(std::span<const X> xs, double t, MaybeTangent v_B, MaybeTangent a_B, MaybeTangent j_B) const
{
  return eval_x_impl(xs, t, v_B, a_B, j_B);
}

template<LieGroup X, std::size_t K>
X SplineVar<X, K>::eval_x(const VarMap & vm, double t, MaybeTangent v_B, MaybeTangent a_B, MaybeTangent j_B) const
{
  const auto var_to_ptr = [](const Var<X> & var) -> const VarBase * { return &var; };
  const auto ptr_to_val = [&vm](const VarBase * ptr) -> X { return std::get<X>(vm.at(ptr)); };

  const auto xs = m_atomic_vars | std::views::transform(var_to_ptr) | std::views::transform(ptr_to_val);

  return eval_x_impl(xs, t, v_B, a_B, j_B);
}

template<LieGroup X, std::size_t K>
typename SplineVar<X, K>::TrajectoryDer SplineVar<X, K>::eval_dx_dxs(
  std::span<const X> xs, double t, MaybeTrajectoryDer dv_dxs, MaybeTrajectoryDer da_dxs) const
{
  return eval_dx_dxs_impl(xs, t, dv_dxs, da_dxs);
}

template<LieGroup X, std::size_t K>
typename SplineVar<X, K>::TrajectoryDer
SplineVar<X, K>::eval_dx_dxs(const VarMap & vm, double t, MaybeTrajectoryDer dv_dxs, MaybeTrajectoryDer da_dxs) const
{
  const auto var_to_ptr = [](const Var<X> & var) -> const VarBase * { return &var; };
  const auto ptr_to_val = [&vm](const VarBase * ptr) -> X { return std::get<X>(vm.at(ptr)); };

  const auto xs = m_atomic_vars | std::views::transform(var_to_ptr) | std::views::transform(ptr_to_val);

  return eval_dx_dxs_impl(xs, t, dv_dxs, da_dxs);
}

template<LieGroup X, std::size_t K>
const std::vector<Var<X>> & SplineVar<X, K>::knots() const
{
  return m_atomic_vars;
}

template<LieGroup X, std::size_t K>
std::vector<Var<X>> & SplineVar<X, K>::knots()
{
  return m_atomic_vars;
}

template<LieGroup X, std::size_t K>
std::vector<const VarBase *> SplineVar<X, K>::underlying_vars() const
{
  std::vector<const VarBase *> ret(m_atomic_vars.size());
  for (auto i = 0u; i < m_atomic_vars.size(); ++i) { ret[i] = &m_atomic_vars.at(i); }
  return ret;
}

template<LieGroup X, std::size_t K>
std::size_t SplineVar<X, K>::underlying_dofs(double) const
{
  return (K + 1) * Dof<X>;
}

template<LieGroup X, std::size_t K>
std::vector<const VarBase *> SplineVar<X, K>::underlying_vars(double t) const
{
  const auto [istar, u] = get_istar_u(t);

  std::vector<const VarBase *> ret(K + 1);
  for (auto i = 0u; i < K + 1; ++i) { ret[i] = &m_atomic_vars.at(istar + i); }
  return ret;
}

template<LieGroup X, std::size_t K>
X SplineVar<X, K>::eval_x_impl(
  std::ranges::sized_range auto xs, double t, MaybeTangent v_B, MaybeTangent a_B, MaybeTangent j_B) const
{
  const auto [istar, u] = get_istar_u(t);

  auto xs_active = xs | std::views::drop(istar) | std::views::take(K + 1);

  const X x = cspline_eval_gs<K>(xs_active, Bt<K>, u, v_B, a_B, j_B);

  if (v_B.has_value()) { *v_B /= m_dt; }
  if (a_B.has_value()) { *a_B /= fpow<2>(m_dt); }
  if (j_B.has_value()) { *j_B /= fpow<3>(m_dt); }

  return x;
}

template<LieGroup X, std::size_t K>
typename SplineVar<X, K>::TrajectoryDer SplineVar<X, K>::eval_dx_dxs_impl(
  std::ranges::sized_range auto xs, double t, MaybeTrajectoryDer dv_dxs, MaybeTrajectoryDer da_dxs) const
{
  const auto [istar, u] = get_istar_u(t);

  auto xs_active = xs | std::views::drop(istar) | std::views::take(K + 1);

  typename SplineVar<X, K>::TrajectoryDer dx_dxs = cspline_eval_dg_dgs<K>(xs_active, Bt<K>, u, dv_dxs, da_dxs);

  if (dv_dxs.has_value()) { *dv_dxs /= m_dt; }
  if (da_dxs.has_value()) { *da_dxs /= fpow<2>(m_dt); }

  return dx_dxs;
}

template<LieGroup X, std::size_t K>
std::pair<std::size_t, double> SplineVar<X, K>::get_istar_u(double t) const
{
  const auto [tmin, tmax] = tlim();
  if (t < tmin) { throw std::invalid_argument(fmt::format("Time {} smaller than spline start {}", t, m_tmin)); }
  if (t >= tmax) { throw std::invalid_argument(fmt::format("Time {} greater than spline end {}", t, tmax)); }

  const auto istar = static_cast<std::size_t>((t - m_tmin) / m_dt);
  const double u   = (t - m_tmin - static_cast<double>(istar) * m_dt) / m_dt;
  return {istar, u};
}

}  // namespace smooth::calib
