// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include <any>
#include <memory>
#include <optional>
#include <span>

#include <ezconfig/yaml_fwd.hpp>
#include <smooth/concepts/lie_group.hpp>
#include <smooth/manifolds/any.hpp>

#include "derivative.hpp"

namespace smooth::calib {

// forward declarations
class ExprBase;
class VarBase;

/// @brief Values of multiple expressions.
using ValueMap = std::unordered_map<const ExprBase *, AnyManifold>;
/// @brief Derivatives of a single expression w.r.t. variables.
using Der = ExprDerivative;
/// @brief Derivatives of multiple expressions w.r.t. variables.
using DerivativeMap = ExprDerivativeMap;

template<typename T>
using MaybeRef = std::optional<std::reference_wrapper<T>>;

/// @brief Expression abstract base class
class ExprBase
{
public:
  struct FactoryArg
  {
    const std::unordered_map<std::string, std::shared_ptr<ExprBase>> & exprs;
  };

  virtual ~ExprBase();

  /**
   * @brief Construct from factory.
   */
  static std::shared_ptr<ExprBase> Create(const YAML::Node & yaml, const FactoryArg & args);

  /**
   * @brief Degrees of freedom of expression.
   */
  virtual Eigen::Index dof() const = 0;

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

/// @brief Declare a global factory for ExprBase.
EZ_FACTORY_DECLARE(smooth::calib::ExprBase, const YAML::Node &, const smooth::calib::ExprBase::FactoryArg &);

/// @brief Macro to register a trajectory class with the global factory.
#define CALIB_EXPR_REGISTER(tag, Derived, Config)                                \
  EZ_FACTORY_REGISTER(                                                           \
    tag,                                                                         \
    [](const YAML::Node & y, const smooth::calib::ExprBase::FactoryArg & args) { \
      return std::make_unique<Derived>(y.as<Config>(), args);                    \
    },                                                                           \
    smooth::calib::ExprBase,                                                     \
    const YAML::Node &,                                                          \
    const smooth::calib::ExprBase::FactoryArg &);
