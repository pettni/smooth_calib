// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include <memory>
#include <optional>

#include <ezconfig/factory.hpp>
#include <smooth/lie_groups/scalar.hpp>

#include "expr.hpp"

namespace smooth::calib {

class TrajBase
{
public:
  struct FactoryArg
  {
    const std::unordered_map<std::string, std::shared_ptr<ExprBase>> & exprs;
    const std::unordered_map<std::string, std::shared_ptr<TrajBase>> & trajs;
  };

  virtual ~TrajBase();
  virtual Eigen::Index dof() const = 0;

  static std::shared_ptr<TrajBase> Create(const YAML::Node & yaml, const FactoryArg & args);

  /**
   * @brief Set name of trajectory.
   */
  void set_name(std::string_view name) const;

  /**
   * @brief Access name of trajectory.
   */
  std::string name() const;

protected:
  TrajBase();

private:
  mutable std::optional<std::string> m_name;
};

}  // namespace smooth::calib

/// @brief Declare a global factory for TrajBase.
EZ_FACTORY_DECLARE(smooth::calib::TrajBase, const YAML::Node &, const smooth::calib::TrajBase::FactoryArg &);

#define CALIB_TRAJ_CREATE(yaml, expr_map)

/// @brief Macro to register a trajectory class with the global factory.
#define CALIB_TRAJ_REGISTER(tag, Derived, Config)                                \
  EZ_FACTORY_REGISTER(                                                           \
    tag,                                                                         \
    [](const YAML::Node & y, const smooth::calib::TrajBase::FactoryArg & args) { \
      return std::make_unique<Derived>(y.as<Config>(), args);                    \
    },                                                                           \
    smooth::calib::TrajBase,                                                     \
    const YAML::Node &,                                                          \
    const smooth::calib::TrajBase::FactoryArg &);

namespace smooth::calib {
/**
 * @brief Trajectory
 *
 * A trajectory is a function z = f(t) that supports differentiatio w.r.t. t.
 *
 * Evaluating a Trajectory for a given t yields an expression.
 *
 * TODO: Remember emitted expressions so that we can return the same copies when the same time is requested.
 */
template<LieGroup X>
class Traj : public TrajBase
{
public:
  using TrajBase::FactoryArg;

  /**
   * @brief Time interval [t0, t1) where trajectory is defined.
   */
  virtual std::pair<double, double> tlim() const = 0;

  /**
   * @brief Evaluate trajectory value at time point defined by expression.
   */
  virtual std::shared_ptr<const Expr<X>> x(std::shared_ptr<const Expr<double>> t) const = 0;

  /**
   * @brief Evaluate trajectory velocity at time point defined by expression.
   */
  virtual std::shared_ptr<const Expr<Tangent<X>>> v(std::shared_ptr<const Expr<double>> t) const = 0;

  /**
   * @brief Evaluate trajectory acceleration at time point defined by expression.
   */
  virtual std::shared_ptr<const Expr<Tangent<X>>> a(std::shared_ptr<const Expr<double>> t) const = 0;

  /**
   * @brief Evaluate trajectory jerk at time point defined by expression.
   */
  virtual std::shared_ptr<const Expr<Tangent<X>>> j(std::shared_ptr<const Expr<double>> t) const = 0;

  /**
   * @brief Evaluate trajectory value at constant time point.
   */
  std::shared_ptr<const Expr<X>> x_const(double t) const;

  /**
   * @brief Evaluate trajectory velocity at constant time point.
   */
  std::shared_ptr<const Expr<Tangent<X>>> v_const(double t) const;

  /**
   * @brief Evaluate trajectory acceleration at constant time point.
   */
  std::shared_ptr<const Expr<Tangent<X>>> a_const(double t) const;

  /**
   * @brief Evaluate trajectory jerk at constant time point.
   */
  std::shared_ptr<const Expr<Tangent<X>>> j_const(double t) const;

protected:
  Traj();
};

}  // namespace smooth::calib

#include "detail/traj_impl.hpp"
