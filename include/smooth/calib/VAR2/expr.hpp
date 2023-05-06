#pragma once

#include <any>
#include <memory>
#include <optional>
#include <ranges>

#include <fmt/format.h>
#include <smooth/concepts/lie_group.hpp>
#include <smooth/detail/utils.hpp>

namespace smooth::calib {

/// @brief Expression abstract base class
class ExprBase
{
public:
  virtual ~ExprBase() = default;

protected:
  ExprBase() = default;
};

using ValueMap      = std::unordered_map<const ExprBase *, std::any>;
using Der           = std::unordered_map<const ExprBase *, Eigen::MatrixXd>;
using DerivativeMap = std::unordered_map<const ExprBase *, Der>;

template<typename T>
using MaybeRef = std::optional<std::reference_wrapper<T>>;

/**
 * @brief Compute derivative from product rule.
 *
 * @param[out] dx_dz dx/dzs...
 * @param[in] dx_dys Derivative of x w.r.t. ys... Range on form {{y0ptr, dx_dy0}, {y1ptr, dx_dy1}, ...}
 * @param[in] dys_dzs Derivatives of ys w.r.t.  zs...
 *
 * It is assumed that dy_dz[y_ptr] exists for all keys y_ptr in dx_dy.
 */
inline void product_rule(Der & dx_dzs, std::ranges::range auto && dx_dys, const DerivativeMap & dys_dzs)
{
  // zero all existing derivatives (if any)
  for (auto & [zptr, dx_dz] : dx_dzs) { dx_dz.setZero(); }

  // add upp all output derivatives
  for (const auto & [yptr, dx_dy] : dx_dys) {
    const auto xdof = dx_dy.rows();
    const auto ydof = dx_dy.cols();
    for (const auto & [zptr, dy_dz] : dys_dzs.at(yptr)) {
      if (ydof != dy_dz.rows()) {
        throw std::runtime_error(fmt::format("Product rule: dimension mismatch: {}!={}", ydof, dy_dz.rows()));
      }
      const auto zdof = dy_dz.cols();
      if (dx_dzs.contains(zptr)) {
        dx_dzs.at(zptr) += dx_dy * dy_dz;
      } else {
        dx_dzs[zptr] = dx_dy * dy_dz;
      }
    }
  }
}

/**
 * @brief Expression
 *
 * An expression is a function x = f(ys...) where ys... are other expressions.
 *
 * All expressions depend on variables as...
 */
template<LieGroup X>
class Expr : public ExprBase
{
public:
  /**
   * @brief Evaluate expression.
   */
  X operator()(const ValueMap & ys) const
  {
    X x;
    eval(x, ys);
    return x;
  }

  /**
   * @brief Evaluate expression and its derivatives.
   */
  std::pair<X, Der> operator()(const ValueMap & ys, const DerivativeMap & dys_das) const
  {
    X x;
    Der dx_das;
    eval(x, dx_das, ys, dys_das);
    return {x, dx_das};
  }

  /**
   * @brief Evaluate expression in place.
   */
  void eval(X & x, const ValueMap & ys) const { eval_impl(x, std::nullopt, ys, std::nullopt); }

  /**
   * @brief Evaluate expression and its derivatives in place.
   *
   * @param[out] x value
   * @param[out] dx_das derivative wrt atomics
   * @param[in] ys map containing dependent values
   * @param[in] dys_das map containing dependent derivativs
   */
  void eval(X & x, Der & dx_das, const ValueMap & ys, const DerivativeMap & dys_das) const
  {
    eval_impl(x, dx_das, ys, dys_das);
  }

protected:
  /**
   * @brief Evaluate expression and its derivatives.
   *
   * @param[out] x value z to update
   * @param[out] dx_das derivative dz/das... to update
   * @param[in] ys map with values xs
   * @param[in] dys_das map with derivatives dxs.../das...
   */
  virtual void
  eval_impl(X & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das) const = 0;

  /**
   * @brief Called by derived classes to register a dependent expr y
   */
  void register_dep(std::shared_ptr<const ExprBase> y) { m_deps.push_back(std::move(y)); }

  const std::vector<std::shared_ptr<const ExprBase>> & deps() const { return m_deps; }

private:
  std::vector<std::shared_ptr<const ExprBase>> m_deps;
};

/**
 * @brief Expression that is constant.
 */
template<LieGroup X>
class ConstantExpr : public Expr<X>
{
public:
  /**
   * @brief Construct constant expression.
   * @param x expression value.
   */
  ConstantExpr(const X & x) : m_x(x) {}

  /// @brief As above but with rvalue.
  ConstantExpr(X && x) : m_x(std::move(x)) {}

  /// @brief Construct Identity expression.
  static std::shared_ptr<ConstantExpr<X>> Identity(Eigen::Index dof = -1)
  {
    return std::make_shared<ConstantExpr<X>>(::smooth::Identity<X>(dof < 0 ? Dof<X> : dof));
  }

protected:
  void eval_impl(X & x, MaybeRef<Der> dx_das, const ValueMap &, MaybeRef<const DerivativeMap>) const override
  {
    x = m_x;
    if (dx_das.has_value()) { dx_das->get().clear(); }
  }

private:
  X m_x;
};

/**
 * @brief Create expression from a function f: ys... -> (x, dx/dys...) and a list of dependent expressions.
 */
template<LieGroup X, typename ArgTuple>
class FunctionalExpr : public Expr<X>
{
  static constexpr auto NArgs = std::tuple_size_v<ArgTuple>;

public:
  template<typename F, typename... Deps>
    requires(std::is_same_v<Deps, std::shared_ptr<const ExprBase>> && ...)
  FunctionalExpr(F && f, Deps... deps) : m_f(std::forward<F>(f))
  {
    (this->register_dep(deps), ...);
  }

protected:
  void eval_impl(X & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das) const override
  {
    auto ys_vals = [&]<std::size_t... Is>(std::index_sequence<Is...>) {
      return std::forward_as_tuple(
        std::any_cast<const std::tuple_element_t<Is, ArgTuple> &>(ys.at(this->deps().at(Is).get()))...);
    }(std::make_index_sequence<NArgs>());

    if (!dx_das.has_value() || !dys_das.has_value()) {
      std::invoke(m_f, x, ys_vals, std::nullopt);
    } else {
      std::invoke(m_f, x, ys_vals, m_dx_dys);
      auto ptr_view    = this->deps() | std::views::transform([](const auto & x) { return x.get(); });
      auto dx_dys_view = m_dx_dys | std::views::transform(std::identity{});  // why needed?
      product_rule(dx_das.value().get(), utils::zip(ptr_view, dx_dys_view), dys_das.value().get());
    }
  }

private:
  mutable std::array<Eigen::MatrixXd, NArgs> m_dx_dys;  // working memory
  std::function<void(X &, const ArgTuple &, MaybeRef<std::array<Eigen::MatrixXd, NArgs>>)> m_f;
};

/**
 * @brief Trajectory
 *
 * A trajectory is a function z = f(t, xs...) where xs... are other trajectories or expressions.
 */
template<LieGroup X>
class Traj
{
public:
  /// @brief Time interval [t0, t1) where trajectory is defined.
  virtual std::pair<double, double> tlim() const = 0;

  /// @brief Evaluate trajectory at time point.
  virtual std::shared_ptr<const Expr<X>> x(double t) const = 0;

  /// @brief Evaluate trajectory at time point.
  virtual std::shared_ptr<const Expr<Tangent<X>>> v(double t) const = 0;

  /// @brief Evaluate trajectory at time point.
  virtual std::shared_ptr<const Expr<Tangent<X>>> a(double t) const = 0;

  /// @brief Evaluate trajectory at time point.
  virtual std::shared_ptr<const Expr<Tangent<X>>> j(double t) const = 0;

protected:
  Traj() = default;
};

/**
 * @brief An Expr wrapped as a trajectory.
 */
template<LieGroup X>
class ConstantTraj : public Traj<X>
{
public:
  /**
   * @brief Construct from expression.
   */
  ConstantTraj(std::shared_ptr<const Expr<X>> expr)
      : m_expr(std::move(expr)), m_zeroexpr(ConstantExpr<Tangent<X>>::Identity())
  {}

  /// Overrides
  std::pair<double, double> tlim() const override
  {
    static constexpr auto inf = std::numeric_limits<double>::infinity();
    return {-inf, inf};
  };
  std::shared_ptr<const Expr<X>> x(double) const override { return m_expr; };
  std::shared_ptr<const Expr<Tangent<X>>> v(double) const override { return m_zeroexpr; };
  std::shared_ptr<const Expr<Tangent<X>>> a(double) const override { return m_zeroexpr; };
  std::shared_ptr<const Expr<Tangent<X>>> j(double) const override { return m_zeroexpr; };

private:
  std::shared_ptr<const Expr<X>> m_expr;
  std::shared_ptr<const Expr<Tangent<X>>> m_zeroexpr;
};

}  // namespace smooth::calib
