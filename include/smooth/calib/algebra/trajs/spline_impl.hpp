// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include <algorithm>

#include <fmt/format.h>
#include <smooth/spline/cumulative_spline.hpp>

#include "smooth/calib/algebra/exprs/functional_impl.hpp"
#include "smooth/calib/algebra/exprs/var.hpp"
#include "spline.hpp"

namespace smooth::calib {

template<std::size_t K>
static constexpr auto Bt_pre = polynomial_cumulative_basis<PolynomialBasis::Bspline, K, double>();

template<std::size_t K>
inline static const Eigen::Map<const Eigen::Matrix<double, K + 1, K + 1, Eigen::RowMajor>> Bt =
  Eigen::Map<const Eigen::Matrix<double, K + 1, K + 1, Eigen::RowMajor>>(Bt_pre<K>[0].data());

template<LieGroup X, std::size_t K>
class SplineTraj;

template<LieGroup X, std::size_t K, std::size_t Order>
class SplineExpr : public Expr<std::conditional_t<Order == 0, X, Tangent<X>>>
{
  using ValT = std::conditional_t<Order == 0, X, Tangent<X>>;

public:
  SplineExpr(std::shared_ptr<const SplineTraj<X, K>> spline, std::shared_ptr<const Expr<double>> texpr)
      : m_spline(spline), m_texpr(std::move(texpr))
  {
    this->register_static_dep(m_texpr);  // time dep is static
  }

  Eigen::Index dof() const override { return Dof<X>; }

  std::span<const ExprBase * const> dynamic_deps(const ValueMap & ys) const override
  {
    if (!ys.contains(m_texpr.get())) {
      throw std::runtime_error(fmt::format(
        "{}@dynamic_deps: 'ys' does not contain value of '{}' [{}]",
        m_spline->name(),
        m_texpr->name(),
        reinterpret_cast<std::intptr_t>(m_texpr.get())));
    }

    const auto t          = ys.at(m_texpr.get()).get<double>();
    const auto [istar, u] = m_spline->get_istar_u(t);
    m_deps[0]             = m_texpr.get();
    for (auto i = 0u; i < K + 1; ++i) { m_deps[i + 1] = m_spline->m_knots[istar + i].get(); }
    return std::span{m_deps}.subspan(1);  // the last ones are dynamic
  }

  std::span<const ExprBase * const> dynamic_deps_all() const override { return m_spline->m_knots_ptrs; }

protected:
  void eval_impl(
    ValT & val, MaybeRef<Der> dval_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das) const override
  {
    if (!ys.contains(m_texpr.get())) {
      throw std::runtime_error(fmt::format(
        "{}@eval_impl: 'ys' does not contain value of '{}' [{}]",
        m_spline->name(),
        m_texpr->name(),
        reinterpret_cast<std::intptr_t>(m_texpr.get())));
    }

    const auto t          = ys.at(m_texpr.get()).get<double>();
    const auto dt         = m_spline->m_dt;
    const auto [istar, u] = m_spline->get_istar_u(t);

    Tangent<X> v, a, j;
    OptTangent<X> vopt{std::nullopt}, aopt{std::nullopt}, jopt{std::nullopt};

    if (!dval_das.has_value()) {
      if (Order >= 1) { vopt = v; }
      if (Order >= 2) { aopt = a; }
      if (Order >= 3) { jopt = j; }
    } else {
      if (Order >= 0) { vopt = v; }
      if (Order >= 1) { aopt = a; }
      if (Order >= 2) { jopt = j; }
    }

    auto ys_range = m_deps | std::views::drop(1)
                  | std::views::transform([&ys](const ExprBase * ptr) -> const X & { return ys.at(ptr).get<X>(); });

    const auto x = cspline_eval_gs<K>(ys_range, Bt<K>, u, vopt, aopt, jopt);

    if (vopt.has_value()) { *vopt /= dt; }
    if (aopt.has_value()) { *aopt /= dt * dt; }
    if (jopt.has_value()) { *jopt /= dt * dt * dt; }

    // copy in correct value
    if constexpr (Order == 0) { val = x; }
    if constexpr (Order == 1) { val = v; }
    if constexpr (Order == 2) { val = a; }
    if constexpr (Order == 3) { val = j; }

    if (dval_das.has_value()) {
      if (Order >= 3) { throw std::runtime_error("Spline: only derivatives up to order 2 implemented"); }

      SplineJacobian<X, K> dv, da;
      OptSplineJacobian<X, K> dvopt{std::nullopt}, daopt{std::nullopt};

      if (Order >= 1) { dvopt = dv; }
      if (Order >= 2) { daopt = da; }

      auto dx = cspline_eval_dg_dgs<K>(ys_range, Bt<K>, u, dvopt, daopt);

      if (dvopt.has_value()) { *dvopt /= dt; }
      if (daopt.has_value()) { *daopt /= dt * dt; }

      // copy time derivative into temporary memory
      if constexpr (Order == 0) { m_dx_dys[0] = v; }
      if constexpr (Order == 1) { m_dx_dys[0] = a; }
      if constexpr (Order == 2) { m_dx_dys[0] = j; }

      // copy knot derivatives into temporary memory
      for (auto i = 0u; i < K + 1; ++i) {
        if constexpr (Order == 0) { m_dx_dys[i + 1] = dx.template middleCols<Dof<X>>(i * Dof<X>); }
        if constexpr (Order == 1) { m_dx_dys[i + 1] = dv.template middleCols<Dof<X>>(i * Dof<X>); }
        if constexpr (Order == 2) { m_dx_dys[i + 1] = da.template middleCols<Dof<X>>(i * Dof<X>); }
      }

      // product rule to assign derivatives w.r.t. knots
      auto deps_view   = m_deps | std::views::transform(std::identity{});
      auto dx_dys_view = m_dx_dys | std::views::transform(std::identity{});
      dval_das->get().set_zero();
      for (const auto & [y_ptr, dx_dy] : utils::zip(deps_view, dx_dys_view)) {
        dys_das->get().add_with_chain_rule(dval_das->get(), y_ptr, dx_dy);
      }
    }
  }

private:
  // associated spline (it owns the knot expressions)
  std::shared_ptr<const SplineTraj<X, K>> m_spline;

  // own expression of time
  std::shared_ptr<const Expr<double>> m_texpr;

  mutable std::array<const ExprBase *, K + 2> m_deps;   // variables: t, xs...
  mutable std::array<Eigen::MatrixXd, K + 2> m_dx_dys;  // temporary memory for derivatives
};

template<LieGroup X, std::size_t K>
std::shared_ptr<SplineTraj<X, K>>
SplineTraj<X, K>::CreateFromExpr(double t0, double dt, const std::vector<std::shared_ptr<const Expr<X>>> & vars)
{
  return CreateFromExpr(t0, dt, std::vector<std::shared_ptr<const Expr<X>>>{vars});
}

template<LieGroup X, std::size_t K>
std::shared_ptr<SplineTraj<X, K>>
SplineTraj<X, K>::CreateFromExpr(double t0, double dt, std::vector<std::shared_ptr<const Expr<X>>> && vars)
{
  return std::shared_ptr<SplineTraj<X, K>>(new SplineTraj<X, K>(t0, dt, std::move(vars)));
}

template<LieGroup X, std::size_t K>
std::shared_ptr<SplineTraj<X, K>> SplineTraj<X, K>::CreateFromKnots(double t0, double dt, std::size_t n_knots)
{
  const X prior_val            = Identity<X>(Dof<X>);
  const Tangent<X> prior_stdev = Eigen::VectorXd::Ones(Dof<X>);
  std::vector<std::shared_ptr<const Expr<X>>> vars(n_knots);
  for (auto i = 0u; i < n_knots; ++i) {
    vars[i] = std::dynamic_pointer_cast<const Expr<X>>(Var<X>::Create(prior_val, prior_stdev));
  }
  return CreateFromExpr(t0, dt, std::move(vars));
}

template<LieGroup X, std::size_t K>
std::shared_ptr<SplineTraj<X, K>> SplineTraj<X, K>::CreateFromInterval(double t0, double t1, double dt)
{
  const auto n_knots = static_cast<std::size_t>(K) + static_cast<std::size_t>((t1 + dt - t0) / dt);
  return CreateFromKnots(t0, dt, n_knots);
}

template<LieGroup X, std::size_t K>
std::size_t SplineTraj<X, K>::n_knots() const
{
  return m_knots.size();
}

template<LieGroup X, std::size_t K>
const std::vector<std::shared_ptr<const Expr<X>>> & SplineTraj<X, K>::knots() const
{
  return m_knots;
}

template<LieGroup X, std::size_t K>
Eigen::Index SplineTraj<X, K>::dof() const
{
  return Dof<X>;
}

template<LieGroup X, std::size_t K>
std::pair<double, double> SplineTraj<X, K>::tlim() const
{
  return {m_tmin, m_tmin + m_dt * static_cast<double>(n_knots() - K)};
}

template<LieGroup X, std::size_t K>
std::shared_ptr<const Expr<X>> SplineTraj<X, K>::x_impl(std::shared_ptr<const Expr<double>> t) const
{
  const std::string name = fmt::format("{}:x@{}", this->name(), t->name());

  auto ret = std::make_shared<SplineExpr<X, K, 0>>(this->shared_from_this(), std::move(t));
  ret->set_name(name);
  return ret;
}

template<LieGroup X, std::size_t K>
std::shared_ptr<const Expr<Tangent<X>>> SplineTraj<X, K>::v_impl(std::shared_ptr<const Expr<double>> t) const
{
  const std::string name = fmt::format("{}:v@{}", this->name(), t->name());

  auto ret = std::make_shared<SplineExpr<X, K, 1>>(this->shared_from_this(), std::move(t));
  ret->set_name(name);
  return ret;
}

template<LieGroup X, std::size_t K>
std::shared_ptr<const Expr<Tangent<X>>> SplineTraj<X, K>::a_impl(std::shared_ptr<const Expr<double>> t) const
{
  const std::string name = fmt::format("{}:a@{}", this->name(), t->name());

  auto ret = std::make_shared<SplineExpr<X, K, 2>>(this->shared_from_this(), std::move(t));
  ret->set_name(name);
  return ret;
}

template<LieGroup X, std::size_t K>
std::shared_ptr<const Expr<Tangent<X>>> SplineTraj<X, K>::j_impl(std::shared_ptr<const Expr<double>> t) const
{
  const std::string name = fmt::format("{}:j@{}", this->name(), t->name());

  auto ret = std::make_shared<SplineExpr<X, K, 3>>(this->shared_from_this(), std::move(t));
  ret->set_name(name);
  return ret;
}

template<LieGroup X, std::size_t K>
SplineTraj<X, K>::SplineTraj(double t0, double dt, std::vector<std::shared_ptr<const Expr<X>>> && vars)
    : m_tmin(t0), m_dt(dt), m_knots(std::move(vars))
{
  m_knots_ptrs.resize(m_knots.size());
  for (auto i = 0u; const auto & ptr : m_knots) { m_knots_ptrs[i++] = ptr.get(); }
}

template<LieGroup X, std::size_t K>
std::pair<std::size_t, double> SplineTraj<X, K>::get_istar_u(double t) const
{
  const auto [tmin, tmax] = tlim();
  if (t < tmin) { throw std::invalid_argument(fmt::format("Time {} smaller than spline start {}", t, m_tmin)); }
  if (t >= tmax) { throw std::invalid_argument(fmt::format("Time {} greater than spline end {}", t, tmax)); }

  // Division can round a time just below tmax up to the number of spans.
  const auto istar = std::min(static_cast<std::size_t>((t - m_tmin) / m_dt), n_knots() - K - 1);
  const double u   = (t - m_tmin - static_cast<double>(istar) * m_dt) / m_dt;
  return {istar, std::clamp(u, 0., 1.)};
}

}  // namespace smooth::calib
