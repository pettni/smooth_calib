#pragma once

#include <smooth/spline/cumulative_spline.hpp>

#include "traj.hpp"

namespace smooth::calib {

template<std::size_t K>
static constexpr auto Bt_pre = polynomial_cumulative_basis<PolynomialBasis::Bspline, K, double>();

template<std::size_t K>
inline static const Eigen::Map<const Eigen::Matrix<double, K + 1, K + 1, Eigen::RowMajor>> Bt =
  Eigen::Map<const Eigen::Matrix<double, K + 1, K + 1, Eigen::RowMajor>>(Bt_pre<K>[0].data());

namespace detail {

template<typename T, typename Seq>
struct repeated_tuple;

template<typename T, std::size_t... Is>
struct repeated_tuple<T, std::index_sequence<Is...>>
{
  template<typename _T, std::size_t K>
  using elem = _T;

  using type = std::tuple<elem<T, Is>...>;
};

template<typename T, std::size_t K>
using repeated_tuple_t = repeated_tuple<T, std::make_index_sequence<K>>::type;

template<typename T, std::size_t K>
auto tpl_view(const repeated_tuple_t<const T &, K> & tpl)
{
  auto ys_arr =
    [&tpl]<std::size_t... Is>(std::index_sequence<Is...>) -> std::array<std::reference_wrapper<const T>, K> {
    return {std::get<Is>(tpl)...};
  }(std::make_index_sequence<K>());
  return ys_arr | std::views::transform([](const auto & x) { return x.get(); });
}

}  // namespace detail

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
    const auto t          = std::any_cast<double>(ys.at(m_deps[0]));
    const auto [istar, u] = m_spline->get_istar_u(t);
    m_deps[0]             = m_texpr.get();
    for (auto i = 0u; i < K + 1; ++i) { m_deps[i + 1] = m_spline->m_knots[istar + i].get(); }
    return std::span{m_deps}.subspan(1);  // the last ones are dynamic
  }

protected:
  void eval_impl(
    ValT & val, MaybeRef<Der> dval_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das) const override
  {
    const auto t          = std::any_cast<double>(ys.at(m_deps[0]));
    const auto [istar, u] = m_spline->get_istar_u(t);

    // check that static vars make sense
    // if (!m_deps[1] != m_spline->m_knots[istar].get()) {
    //   throw std::runtime_error("Failure in spline evaluation, must call dynamic_deps() before eval_impl().");
    // }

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

    auto ys_range = m_deps | std::views::drop(1) | std::views::transform([&ys](const ExprBase * ptr) -> const X & {
                      return std::any_cast<const X &>(ys.at(ptr));
                    });

    const auto x = cspline_eval_gs<K>(ys_range, Bt<K>, u, vopt, aopt, jopt);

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
      product_rule(dval_das->get(), utils::zip(deps_view, dx_dys_view), dys_das->get());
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

/**
 * @brief A Lie group Product between Trajectories.
 */
template<LieGroup X, std::size_t K>
class SplineTraj : public Traj<X>, public std::enable_shared_from_this<SplineTraj<X, K>>
{
public:
  /**
   * @brief Create spline trajectory with specified number of knots.
   */
  static std::shared_ptr<SplineTraj>
  CreateFromExpr(double t0, double dt, std::vector<std::shared_ptr<const Expr<X>>> && vars)
  {
    return std::shared_ptr<SplineTraj<X, K>>(new SplineTraj<X, K>(t0, dt, std::move(vars)));
  }

  /**
   * @brief Create spline trajectory with specified number of knots.
   */
  static std::shared_ptr<SplineTraj> CreateFromInterval(double t0, double t_max, double dt)
  {
    const auto n_knots = static_cast<std::size_t>(K) + static_cast<std::size_t>((t_max + dt - t0) / dt);
    return CreateFromKnots(t0, dt, n_knots);
  }

  /**
   * @brief Create spline trajectory with specified number of knots.
   *
   * TODO: should create variables here.
   */
  static std::shared_ptr<SplineTraj> CreateFromKnots(double t0, double dt, std::size_t n_knots)
  {
    const X prior          = Identity<X>(Dof<X>);
    const Tangent<X> stdev = Eigen::VectorXd::Ones(Dof<X>);
    std::vector<std::shared_ptr<const Expr<X>>> vars(n_knots);
    for (auto i = 0u; i < n_knots; ++i) { vars[i] = ConstantExpr<X>::Identity(); }
    return CreateFromExpr(t0, dt, std::move(vars));
  }

  /**
   * @brief Number of knots.
   */
  std::size_t n_knots() const { return m_knots.size(); }

  /// Overrides
  std::pair<double, double> tlim() const override
  {
    return {m_tmin, m_tmin + m_dt * static_cast<double>(n_knots() - K)};
  }
  std::shared_ptr<const Expr<X>> x(std::shared_ptr<const Expr<double>> t) const override
  {
    const std::string name = fmt::format("{}:x@{}", this->name(), t->name());

    auto ret = std::make_shared<SplineExpr<X, K, 0>>(this->shared_from_this(), std::move(t));
    ret->set_name(name);
    return ret;
  }
  std::shared_ptr<const Expr<Tangent<X>>> v(std::shared_ptr<const Expr<double>> t) const override
  {
    const std::string name = fmt::format("{}:v@{}", this->name(), t->name());

    auto ret = std::make_shared<SplineExpr<X, K, 1>>(this->shared_from_this(), std::move(t));
    ret->set_name(name);
    return ret;
  }
  std::shared_ptr<const Expr<Tangent<X>>> a(std::shared_ptr<const Expr<double>> t) const override
  {
    const std::string name = fmt::format("{}:a@{}", this->name(), t->name());

    auto ret = std::make_shared<SplineExpr<X, K, 2>>(this->shared_from_this(), std::move(t));
    ret->set_name(name);
    return ret;
  }
  std::shared_ptr<const Expr<Tangent<X>>> j(std::shared_ptr<const Expr<double>> t) const override
  {
    const std::string name = fmt::format("{}:j@{}", this->name(), t->name());

    auto ret = std::make_shared<SplineExpr<X, K, 3>>(this->shared_from_this(), std::move(t));
    ret->set_name(name);
    return ret;
  }

private:
  // Hidden constructor so that it can only be constructed via factories.
  SplineTraj(double t0, double dt, std::vector<std::shared_ptr<const Expr<X>>> && vars)
      : m_tmin(t0), m_dt(dt), m_knots(std::move(vars))
  {}

  /// @brief Normalized spline evaluation time
  std::pair<std::size_t, double> get_istar_u(double t) const
  {
    const auto [tmin, tmax] = tlim();
    if (t < tmin) { throw std::invalid_argument(fmt::format("Time {} smaller than spline start {}", t, m_tmin)); }
    if (t >= tmax) { throw std::invalid_argument(fmt::format("Time {} greater than spline end {}", t, tmax)); }

    const auto istar = static_cast<std::size_t>((t - m_tmin) / m_dt);
    const double u   = (t - m_tmin - static_cast<double>(istar) * m_dt) / m_dt;
    return {istar, u};
  }

  double m_tmin{}, m_dt{};
  std::vector<std::shared_ptr<const Expr<X>>> m_knots;

  friend class SplineExpr<X, K, 0>;
  friend class SplineExpr<X, K, 1>;
  friend class SplineExpr<X, K, 2>;
  friend class SplineExpr<X, K, 3>;
};

}  // namespace smooth::calib
