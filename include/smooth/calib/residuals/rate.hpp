// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <boost/hana/define_struct.hpp>

#include "residual.hpp"
#include "smooth/calib/sensors/gyro.hpp"

namespace smooth::calib {

/**
 * @brief A residual is a function
 *  h : X -> R^{n_y},
 * where X is the set of all optimization variables.
 */
class RateResidual : public Residual
{
public:
  struct Config
  {
    BOOST_HANA_DEFINE_STRUCT(
      Config,
      /// @brief Name of sensor
      (std::string, gyro));
  };

  RateResidual(
    const std::shared_ptr<const Gyro> & gyro,
    double t_S,
    const Eigen::Vector3d & y        = Eigen::Vector3d::Zero(),
    const Eigen::Matrix3d & sqrt_inf = Eigen::Matrix3d::Identity());

  RateResidual(const Config & config, const FactoryArg & arg);

  // Overrides
  Eigen::Index dof() const override;

protected:
  void eval_impl(Eigen::VectorXd & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das)
    const override;

private:
  /// @brief Measurement result
  Eigen::Vector3d m_y{Eigen::Vector3d::Zero()};
  /// @brief Measurement square root information.
  Eigen::Matrix3d m_sqrt_inf{Eigen::Matrix3d::Identity()};
  /// @brief Sensor velocity in body frame.
  std::shared_ptr<const Expr<Tangent<SE3d>>> m_v_S;
  /// @brief Sensor velocity in body frame.
  std::shared_ptr<const Expr<Tangent<Vec3d>>> m_bias;
  /// @brief Sensor velocity in body frame.
  std::shared_ptr<const Expr<Tangent<Vec3d>>> m_scaling;
  /// @brief Sensor velocity in body frame.
  std::shared_ptr<const Expr<Tangent<Vec6d>>> m_cross_sensitivity;
};

}  // namespace smooth::calib
