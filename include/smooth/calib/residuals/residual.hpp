// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <memory>

#include "../data/data_source.hpp"
#include "../expr/expr.hpp"
#include "../losses/loss.hpp"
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
    std::unordered_map<std::string, Dataset> data;
    std::unordered_map<std::string, std::shared_ptr<Sensor>> sensors;
  };
  // struct Config
  // {
  //   using DataMap   = std::unordered_map<std::string, Dataset>;
  //   using SensorMap = std::unordered_map<std::string, std::shared_ptr<Sensor>>;
  //
  //   virtual ~Config() = default;
  //
  //   /**
  //    * @brief Create residuals from data and sensors.
  //    *
  //    * @param t0 base time. Residuals for a data sample with time t are created with relative time stamp tau = t -
  //    t0.
  //    * @param data available datasets.
  //    * @param sensors available sensors.
  //    *
  //    * @note Implementations of this function may create additional variables pertaining to the residuals themselves.
  //    */
  //   virtual std::vector<std::shared_ptr<Residual>>
  //   create_residuals(const std::chrono::nanoseconds t0, const DataMap & data, const SensorMap & sensors) const = 0;
  // };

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
   * Residual loss value.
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
  // void update_with_loss(ValueMap & ys, MaybeRef<DerivativeMap> dys_das = {}) const;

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

  Eigen::Index dof() const = 0;

private:
  std::shared_ptr<Loss> m_loss{nullptr};
  bool m_loss_coefwise{false};
};

}  // namespace smooth::calib
