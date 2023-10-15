// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <memory>

#include <ezconfig/factory.hpp>

#include "smooth/calib/algebra/exprs/expr.hpp"
#include "smooth/calib/data/data_source.hpp"
#include "smooth/calib/losses/loss.hpp"
#include "smooth/calib/sensors/sensor.hpp"

namespace open3d::geometry {
class Geometry3D;  // forward-declaration
}

namespace smooth::calib {

/**
 * @brief A residual is a function
 *  h : X -> R^{n_y},
 * where X is the set of all optimization variables.
 */
class Residual : public Expr<Eigen::VectorXd>
{
public:
  Residual();

  struct FactoryArg
  {
    std::chrono::nanoseconds t_ref{0};
    const std::unordered_map<std::string, std::shared_ptr<ExprBase>> & exprs;
    const std::unordered_map<std::string, std::shared_ptr<Sensor>> & sensors;
    const std::unordered_map<std::string, Dataset> & data;
  };

  /// @brief Create residuals using the global registry.
  static std::vector<std::unique_ptr<Residual>> Create(const YAML::Node & yaml, const FactoryArg & args);

  /**
   * @brief Set loss function.
   *
   * @param rho loss function (nullptr corresponds to square loss).
   * @param is_coefwise use coefficient-wise loss
   *
   * rho defines a function \f$ \rho(x) \f$ s.t. the loss is
   * \f[
   *   l(x) = (1/2) \rho \left( r^T(x) r(x) \right)
   * \f]
   * or, in the coefficient-wise case,
   * \f[
   *   l(x) = \frac{1}{2} a^2 \sum_i \rho \left( r_i^2 / a^2 \right)
   * \f]
   */
  void set_loss_function(const std::shared_ptr<Loss> & rho = nullptr, bool is_coefwise = false);

  /**
   * @brief Set loss function (rvalue version).
   */
  void set_loss_function(std::shared_ptr<Loss> && rho, bool is_coefwise = false);

  /**
   * Compute loss value of residual.
   *
   * If the loss is not coefficient-wise, it is
   * \f[
   *   l(x) = \frac{1}{2} a^2 \rho \left( r^T(x) r(x) / a^2 \right)
   * \f]
   * for a coefficient-wise loss, it is
   * \f[
   *   l(x) = \frac{1}{2} a^2 \sum_i \rho \left( r_i^2 / a^2 \right)
   * \f]
   *
   * The loss-compensated jacobian blocks are
   * J_comp(x) = sqrt(drho) ( I - alpha * rr' / ||r||^2 ) J.
   */
  double loss(const VecXd & r) const;

  /**
   * @brief Update value and jacobian to be compatible with loss function.
   */
  void loss_update(VecXd & r, MaybeRef<ExprDerivative> dx_das = {}) const;

  /**
   * @brief Return geometry.
   *
   * Returns nullptr if residual does not have visualization geometry.
   */
  virtual std::shared_ptr<open3d::geometry::Geometry3D> get_geometry() const;

  /**
   * @brief Update geometry.
   *
   * @param ys values.
   */
  virtual void update_geometry(const ValueMap & ys) const;

  /**
   * @brief Residual degrees of freedom.
   */
  Eigen::Index dof() const = 0;

private:
  std::shared_ptr<Loss> m_loss{nullptr};
  bool m_loss_coefwise{false};
};

}  // namespace smooth::calib

EZ_GENERAL_FACTORY_DECLARE(
  true, smooth::calib::Residual, const YAML::Node &, const smooth::calib::Residual::FactoryArg &);

/**
 * @brief Register a residual factory.
 *
 * Note: Derived must have a member Derived::Config and a static method Create with signature
 *   (Config, FactoryArg) -> std::vector<std::unique_ptr<Residual>>
 */
#define CALIB_RESIDUAL_REGISTER(tag, Derived)                                       \
  EZ_GENERAL_FACTORY_REGISTER(                                                      \
    true,                                                                           \
    tag,                                                                            \
    [](const YAML::Node & yaml, const smooth::calib::Residual::FactoryArg & args) { \
      return Derived::Create(yaml.as<Derived::Config>(), args);                     \
    },                                                                              \
    smooth::calib::Residual,                                                        \
    const YAML::Node &,                                                             \
    const smooth::calib::Residual::FactoryArg &)
