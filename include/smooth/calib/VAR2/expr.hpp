// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include <any>
#include <memory>
#include <optional>
#include <ranges>
#include <span>

#include <fmt/format.h>
#include <smooth/concepts/lie_group.hpp>
#include <smooth/detail/utils.hpp>

namespace smooth::calib {

// forward declarations
class ExprBase;
class VarBase;

/// @brief Values of multiple expressions.
using ValueMap = std::unordered_map<const ExprBase *, std::any>;
/// @brief Derivatives of a single expression w.r.t. variables.
using Der = std::unordered_map<const VarBase *, Eigen::MatrixXd>;
/// @brief Derivatives of multiple expressions w.r.t. variables.
using DerivativeMap = std::unordered_map<const ExprBase *, Der>;

template<typename T>
using MaybeRef = std::optional<std::reference_wrapper<T>>;

enum class ExprType {
  FIXED,     // expr only depends on other fixed expressions
  DERIVED,   // expr depends on variables
  VARIABLE,  // expr IS a variable (must inherit from VarBase)
};

/// @brief Expression abstract base class
class ExprBase
{
public:
  virtual ~ExprBase() = default;

  /**
   * @brief Degrees of freedom of expression.
   */
  virtual Eigen::Index dof() const = 0;

  /**
   * @brief Expression type.
   *
   * An expression that has no dependencies but is not fixed is a VARIABLE.
   */
  virtual ExprType type() const
  {
    constexpr auto pred    = [](const auto * ptr) { return ptr->type() == ExprType::FIXED; };
    bool all_static_fixed  = std::ranges::all_of(static_deps(), pred);
    bool all_dynamic_fixed = std::ranges::all_of(dynamic_deps_all(), pred);
    return (all_static_fixed && all_dynamic_fixed) ? ExprType::FIXED : ExprType::DERIVED;
  }

  /**
   * @brief List of static dependencies.
   */
  std::span<const ExprBase * const> static_deps() const { return m_static_deps; }

  /**
   * @brief List of dynamic dependencies (dependencies that are determined from the value of static dependencies).
   *
   * When this function is called the values of all static dependencies are in 'ys'.
   *
   * The default implementation has no dynamic dependencies.
   */
  virtual std::span<const ExprBase * const> dynamic_deps(const ValueMap & ys) const { return {}; }

  /**
   * @brief List of all possible dynamic dependencies.
   *
   * Needed to construct the full dependency tree.
   *
   * The default implementation has no dynamic dependencies.
   */
  virtual std::span<const ExprBase * const> dynamic_deps_all() const { return {}; }

  /**
   * @brief Update values and derivatives.
   *
   * When this function is called ys and dys_das must contain values for all dependencies (static and dynamic).
   */
  virtual void update(ValueMap & ys, MaybeRef<DerivativeMap> dys_das = {}) const = 0;

  void set_name(std::string_view name) { m_name = name; }

  std::string name() const
  {
    if (m_name.has_value()) {
      return *m_name;
    } else {
      return std::to_string(reinterpret_cast<uintptr_t>(this));
    }
  }

protected:
  /**
   * @brief Protected constructor.
   */
  ExprBase() = default;

  /**
   * @brief Register static dependency.
   */
  void register_static_dep(const ExprBase * ptr) { m_static_deps.push_back(ptr); }
  void register_static_dep(const std::shared_ptr<const ExprBase> & ptr) { m_static_deps.push_back(ptr.get()); }

private:
  std::vector<const ExprBase *> m_static_deps;

  std::optional<std::string> m_name{};
};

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

  /// Overrides
  Eigen::Index dof() const override { return ::smooth::Dof<X>; }
  void update(ValueMap & ys, MaybeRef<DerivativeMap> dys_das = {}) const override final
  {
    const ExprBase * ptr = this;
    if (!ys.contains(ptr)) { ys.insert({ptr, Identity<X>()}); }
    if (dys_das.has_value() && !dys_das->get().contains(ptr)) { dys_das->get().insert({ptr, Der{}}); }

    if (!dys_das.has_value()) {
      eval_impl(std::any_cast<X &>(ys.at(ptr)), std::nullopt, ys, std::nullopt);
    } else {
      eval_impl(std::any_cast<X &>(ys.at(ptr)), dys_das->get().at(ptr), ys, dys_das);
    }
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
};

/**
 * @brief Expression that is constant.
 */
template<LieGroup X>
class ConstantExpr : public Expr<X>
{
public:
  /// @brief Construct Identity expression.
  static std::shared_ptr<ConstantExpr<X>> Create(const X & x)
  {
    return std::shared_ptr<ConstantExpr<X>>(new ConstantExpr<X>(x));
  }

  /// @brief Construct Identity expression.
  static std::shared_ptr<ConstantExpr<X>> CreateIdentity(Eigen::Index dof = -1)
  {
    return Create(::smooth::Identity<X>(dof < 0 ? Dof<X> : dof));
  }

  /// Overrides
  Eigen::Index dof() const override { return ::smooth::dof(m_x); }

protected:
  void eval_impl(X & x, MaybeRef<Der> dx_das, const ValueMap &, MaybeRef<const DerivativeMap>) const override
  {
    x = m_x;
    if (dx_das.has_value()) { dx_das->get().clear(); }
  }

private:
  /**
   * @brief Construct constant expression.
   * @param x expression value.
   */
  ConstantExpr(const X & x) : m_x(x) {}

  /// @brief As above but with rvalue.
  ConstantExpr(X && x) : m_x(std::move(x)) {}

  X m_x;
};

/**
 * @brief Create expression from a function f: ys... -> (x, dx/dys...) and a list of static dependencies.
 */
template<LieGroup X, typename ArgTuple>
  requires(Dof<X> > 0)
class FunctionalExpr : public Expr<X>
{
  static constexpr auto NArgs = std::tuple_size_v<ArgTuple>;

public:
  template<typename F, typename... Deps>
    requires(std::convertible_to<std::decay_t<Deps>, std::shared_ptr<const ExprBase>> && ...)
  FunctionalExpr(F && f, Deps &&... deps) : m_f(std::forward<F>(f)), m_deps{std::forward<Deps>(deps)...}
  {
    if (m_deps.size() != NArgs) {
      throw std::runtime_error(fmt::format("FunctionalExpr(): expected {} expr, got {}", NArgs, m_deps.size()));
    }
    for (const auto & dep : m_deps) { this->register_static_dep(dep); }
  }

protected:
  void eval_impl(X & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das) const override
  {
    auto ys_vals = [&]<std::size_t... Is>(std::index_sequence<Is...>) {
      return std::forward_as_tuple(
        std::any_cast<const std::tuple_element_t<Is, ArgTuple> &>(ys.at(this->static_deps()[Is]))...);
    }(std::make_index_sequence<NArgs>());

    if (!dx_das.has_value() || !dys_das.has_value()) {
      std::invoke(m_f, x, ys_vals, std::nullopt);
    } else {
      std::invoke(m_f, x, ys_vals, m_dx_dys);
      auto dx_dys_view = m_dx_dys | std::views::transform(std::identity{});  // why?
      product_rule(dx_das.value().get(), utils::zip(this->static_deps(), dx_dys_view), dys_das.value().get());
    }
  }

private:
  mutable std::array<Eigen::MatrixXd, NArgs> m_dx_dys;  // working memory
  std::function<void(X &, const ArgTuple &, MaybeRef<std::array<Eigen::MatrixXd, NArgs>>)> m_f;
  std::vector<std::shared_ptr<const ExprBase>> m_deps;
};

}  // namespace smooth::calib
