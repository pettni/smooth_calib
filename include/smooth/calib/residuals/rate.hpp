// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <boost/hana/define_struct.hpp>

#include "smooth/calib/sensors/gyro.hpp"
#include "residual.hpp"

namespace smooth::calib {

/**
 * @brief Residual for a rate measurement from a gyro.
 */
class RateResidual : public Residual
{
public:
  struct Config
  {
    BOOST_HANA_DEFINE_STRUCT(
      Config,
      /// @brief Name of sensor
      (std::string, gyro),
      /// @brief Name of dataset.
      (std::string, dataset),
      /// @brief Square root information diagonal.
      (Vec3d, sqrt_inf));
  };

  /**
   * @brief Constructor.
   *
   * @param gyro Sensor that performed the measurement.
   * @param t_S time of measurement.
   * @param y measurement result.
   * @param sqrt_inf square root information of measurement.
   */
  RateResidual(
    const std::shared_ptr<const Gyro> & gyro,
    double t_S,
    const Eigen::Vector3d & y        = Eigen::Vector3d::Zero(),
    const Eigen::Matrix3d & sqrt_inf = Eigen::Matrix3d::Identity());

  /**
   * @brief Create residuals from config.
   */
  static std::vector<std::unique_ptr<Residual>> Create(const Config & config, const Residual::FactoryArg & args);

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
  /// @brief Gyro velocity in body frame.
  std::shared_ptr<const Expr<Tangent<SE3d>>> m_v_S;
  /// @brief Gyro calibration expressions.
  std::shared_ptr<const Expr<Tangent<Vec3d>>> m_bias;
  std::shared_ptr<const Expr<Tangent<Vec3d>>> m_scaling;
  std::shared_ptr<const Expr<Tangent<Vec6d>>> m_cross_sensitivity;
};

}  // namespace smooth::calib
