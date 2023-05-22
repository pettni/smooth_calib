// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include <any>
#include <memory>
#include <optional>
#include <span>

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
  virtual ~ExprBase();

  /**
   * @brief Degrees of freedom of expression.
   */
  virtual Eigen::Index dof() const = 0;

  /**
   * @brief Expression type.
   *
   * An expression that has no dependencies but is not fixed is a VARIABLE.
   */
  virtual ExprType type() const;

  /**
   * @brief List of static dependencies.
   */
  std::span<const ExprBase * const> static_deps() const;

  /**
   * @brief List of dynamic dependencies (dependencies that are determined from the value of static dependencies).
   *
   * When this function is called the values of all static dependencies are in 'ys'.
   *
   * The default implementation has no dynamic dependencies.
   */
  virtual std::span<const ExprBase * const> dynamic_deps(const ValueMap & ys) const;

  /**
   * @brief List of all possible dynamic dependencies.
   *
   * Needed to construct the full dependency tree.
   *
   * The default implementation has no dynamic dependencies.
   */
  virtual std::span<const ExprBase * const> dynamic_deps_all() const;

  /**
   * @brief Update values and derivatives.
   *
   * When this function is called ys and dys_das must contain values for all dependencies (static and dynamic).
   */
  virtual void update(ValueMap & ys, MaybeRef<DerivativeMap> dys_das = {}) const = 0;

  /**
   * @brief Set name of the expression (mutable).
   */
  void set_name(std::string_view name) const;

  std::string name() const;

protected:
  /**
   * @brief Protected constructor.
   */
  ExprBase();

  /**
   * @brief Register static dependency.
   */
  void register_static_dep(const ExprBase * ptr);
  void register_static_dep(const std::shared_ptr<const ExprBase> & ptr);

private:
  std::vector<const ExprBase *> m_static_deps;

  mutable std::optional<std::string> m_name{};
};
}  // namespace smooth::calib
