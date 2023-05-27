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
  DERIVED,   // expr value depends on values of variables
  VARIABLE,  // expr IS a variable (must inherit from VarBase)
  FIXED,     // expr value does not depend on values of variables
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
   */
  virtual ExprType type() const;

  /**
   * @brief All static dependencies of the expression.
   *
   * Those are other expressions that must ALWAYS be evaluated before this expression can be evaluated.
   *
   * The default implementation has no static dependencies.
   */
  virtual std::span<const ExprBase * const> static_deps() const;

  /**
   * @brief Dynamic dependencies of the expression.
   *
   * @param ys value map that contains expression values.
   *
   * @note When this function is called 'ys' contains values of all static dependencies.
   *
   * Dynamic dependencies depend on the values of static dependencies. For example, for a spline expression
   * the time variable determines which spatial variables that are needed for
   * evaluation. In this case time is a static dependency, and spatial variables are dynamic dependencies.
   *
   * The default implementation has no dynamic dependencies.
   */
  virtual std::span<const ExprBase * const> dynamic_deps(const ValueMap & ys) const;

  /**
   * @brief List of all possible dynamic dependencies.
   *
   * This is needed to construct the full expression tree.
   *
   * The default implementation has no dynamic dependencies.
   */
  virtual std::span<const ExprBase * const> dynamic_deps_all() const;

  /**
   * @brief Update values and derivatives.
   *
   * @note When this function is called ys and dys_das (if provided) contain values of
   * all dependencies (static and dynamic).
   */
  virtual void update(ValueMap & ys, MaybeRef<DerivativeMap> dys_das = {}) const = 0;

  /**
   * @brief Set name of the expression.
   *
   * @note This is a const function.
   */
  void set_name(std::string_view name) const;

  /**
   * @brief Access name of expression.
   */
  std::string name() const;

protected:
  /// @brief Constructor
  ExprBase();

  /// @brief Can be used by derived classes to register static dependencies. If these are not used static_deps() must be
  /// overrideen.
  void register_static_dep(const ExprBase * ptr);
  void register_static_dep(const std::shared_ptr<const ExprBase> & ptr);

private:
  std::vector<const ExprBase *> m_static_deps;

  mutable std::optional<std::string> m_name{};
};

}  // namespace smooth::calib
