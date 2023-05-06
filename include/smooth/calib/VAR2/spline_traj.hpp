#pragma once

#include <smooth/spline/cumulative_spline.hpp>

#include "expr.hpp"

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
  auto ys_arr = [&tpl]<std::size_t... Is>(std::index_sequence<Is...>) {
    return std::array<std::reference_wrapper<const T>, K>{std::get<Is>(tpl)...};
  }(std::make_index_sequence<K>());
  return ys_arr | std::views::transform([](const auto & x) { return x.get(); });
}

}  // namespace detail

/**
 * @brief A Lie group Product between Trajectories.
 */
template<LieGroup X, std::size_t K>
class SplineTraj : public Traj<X>
{
public:
  /**
   * @brief Create spline trajectory with existing knots.
   */
  SplineTraj(double t0, double dt, std::vector<std::shared_ptr<Expr<X>>> && vars)
      : m_tmin(t0), m_dt(dt), m_vars(std::move(vars))
  {}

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
    std::vector<std::shared_ptr<Expr<X>>> vars(n_knots);
    for (auto i = 0u; i < n_knots; ++i) { vars[i] = ConstantExpr<X>::Identity(); }

    return std::make_shared<SplineTraj<X, K>>(t0, dt, std::move(vars));
  }

  /**
   * @brief Number of knots.
   */
  std::size_t n_knots() const { return m_vars.size(); }

  /// Overrides
  std::pair<double, double> tlim() const override
  {
    return {m_tmin, m_tmin + m_dt * static_cast<double>(n_knots() - K)};
  }
  std::shared_ptr<const Expr<X>> x(double t) const override
  {
    const auto [istar, u] = get_istar_u(t);

    auto f =
      [u](X & x, detail::repeated_tuple_t<const X &, K + 1> ys, MaybeRef<std::array<Eigen::MatrixXd, K + 1>> dx_dys) {
        x = cspline_eval_gs<K>(detail::tpl_view<X, K + 1>(ys), Bt<K>, u);
        if (dx_dys.has_value()) {
          const auto tmp = cspline_eval_dg_dgs<K>(detail::tpl_view<X, K + 1>(ys), Bt<K>, u);
          for (auto i = 0u; i < K + 1; ++i) { dx_dys->get()[i] = tmp.template middleCols<Dof<X>>(i * Dof<X>); }
        }
      };

    auto expr = [this, istar, f = std::move(f)]<std::size_t... Is>(std::index_sequence<Is...>) {
      return std::make_shared<FunctionalExpr<X, detail::repeated_tuple_t<X, K + 1>>>(
        std::move(f), std::shared_ptr<const ExprBase>(m_vars[istar + Is])...);
    }(std::make_index_sequence<K + 1>());

    return expr;
  }
  std::shared_ptr<const Expr<Tangent<X>>> v(double t) const override
  {
    const auto [istar, u] = get_istar_u(t);

    auto f = [u](
               Tangent<X> & v,
               detail::repeated_tuple_t<const X &, K + 1> ys,
               MaybeRef<std::array<Eigen::MatrixXd, K + 1>> dv_dys) {
      cspline_eval_gs<K>(detail::tpl_view<X, K + 1>(ys), Bt<K>, u, v);

      if (dv_dys.has_value()) {
        Eigen::Matrix<double, Dof<X>, -1> tmp(Dof<X>, (K + 1) * Dof<X>);  // TODO: re-use some temp var
        cspline_eval_dg_dgs<K>(detail::tpl_view<X, K + 1>(ys), Bt<K>, u, tmp);
        for (auto i = 0u; i < K + 1; ++i) { dv_dys->get()[i] = tmp.template middleCols<Dof<X>>(i * Dof<X>); }
      }
    };

    auto expr = [this, istar, f = std::move(f)]<std::size_t... Is>(std::index_sequence<Is...>) {
      return std::make_shared<FunctionalExpr<Tangent<X>, detail::repeated_tuple_t<X, K + 1>>>(
        std::move(f), std::shared_ptr<const ExprBase>(m_vars[istar + Is])...);
    }(std::make_index_sequence<K + 1>());

    return expr;
  }
  std::shared_ptr<const Expr<Tangent<X>>> a(double t) const override
  {
    const auto [istar, u] = get_istar_u(t);

    auto f = [u](
               Tangent<X> & a,
               detail::repeated_tuple_t<const X &, K + 1> ys,
               MaybeRef<std::array<Eigen::MatrixXd, K + 1>> da_dys) {
      Tangent<X> v;
      cspline_eval_gs<K>(detail::tpl_view<X, K + 1>(ys), Bt<K>, u, v, a);

      if (da_dys.has_value()) {
        Eigen::Matrix<double, Dof<X>, -1> tmp1(Dof<X>, (K + 1) * Dof<X>), tmp2(Dof<X>, (K + 1) * Dof<X>);
        cspline_eval_dg_dgs<K>(detail::tpl_view<X, K + 1>(ys), Bt<K>, u, tmp1, tmp2);
        for (auto i = 0u; i < K + 1; ++i) { da_dys->get()[i] = tmp2.template middleCols<Dof<X>>(i * Dof<X>); }
      }
    };

    auto expr = [this, istar, f = std::move(f)]<std::size_t... Is>(std::index_sequence<Is...>) {
      return std::make_shared<FunctionalExpr<Tangent<X>, detail::repeated_tuple_t<X, K + 1>>>(
        std::move(f), std::shared_ptr<const ExprBase>(m_vars[istar + Is])...);
    }(std::make_index_sequence<K + 1>());

    return expr;
  }
  std::shared_ptr<const Expr<Tangent<X>>> j(double t) const override
  {
    const auto [istar, u] = get_istar_u(t);

    auto f = [u](
               Tangent<X> & j,
               detail::repeated_tuple_t<const X &, K + 1> ys,
               MaybeRef<std::array<Eigen::MatrixXd, K + 1>> dj_dys) {
      Tangent<X> v, a;
      cspline_eval_gs<K>(detail::tpl_view<X, K + 1>(ys), Bt<K>, u, v, a, j);

      if (dj_dys.has_value()) { throw std::runtime_error("Derivative of spline jerk not implemented"); }
    };

    auto expr = [this, istar, f = std::move(f)]<std::size_t... Is>(std::index_sequence<Is...>) {
      return std::make_shared<FunctionalExpr<Tangent<X>, detail::repeated_tuple_t<X, K + 1>>>(
        std::move(f), std::shared_ptr<const ExprBase>(m_vars[istar + Is])...);
    }(std::make_index_sequence<K + 1>());

    return expr;
  }

private:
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
  std::vector<std::shared_ptr<Expr<X>>> m_vars;
};

}  // namespace smooth::calib
