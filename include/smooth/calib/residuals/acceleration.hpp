// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <boost/hana/define_struct.hpp>

#include "residual.hpp"
#include "smooth/calib/sensors/accelerometer.hpp"

namespace smooth::calib {

/**
 * @brief Acceleration measurement from an accelerometer.
 */
class AccelerationResidual : public Residual
{
public:
  struct Config
  {
    BOOST_HANA_DEFINE_STRUCT(
      Config,
      /// @brief Name of sensor.
      (std::string, accelerometer),
      /// @brief Name of dataset.
      (std::string, dataset),
      /// @brief Square root information diagonal.
      (Vec3d, sqrt_inf),
      /// @brief Gravitation constant.
      (double, g));
  };

  /**
   * @brief Constructor.
   *
   * @param sensor Sensor that performed the measurement. Must have exactly 9 intrinsic parameters.
   * @param t_S time of measurement.
   * @param y measurement result.
   * @param sqrt_inf square root information of measurement.
   * @param g gravity constant.
   */
  AccelerationResidual(
    const std::shared_ptr<const Accelerometer> & sensor,
    double t_S             = 0,
    const Vec3d & y        = Vec3d::Zero(3),
    const Mat3d & sqrt_inf = Mat3d::Identity(3, 3),
    double g               = 9.81);

  /**
   * @brief Create from config.
   */
  static std::vector<std::unique_ptr<Residual>> Create(const Config & config, const Residual::FactoryArg & args);

  /**
   * @brief Access acceleration.
   */
  double g() const;

  // Overrides
  Eigen::Index dof() const override;

protected:
  void eval_impl(Eigen::VectorXd & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das)
    const override;

private:
  /// @brief Acceleration
  double m_g{9.81};
  /// @brief Measurement result
  Eigen::Vector3d m_y{};
  /// @brief Measurement square root information.
  Eigen::Matrix3d m_sqrt_inf{Eigen::Matrix3d::Identity()};
  /// @brief Sensor pose in body frame.
  std::shared_ptr<const Expr<SE3d>> m_P_WS;
  /// @brief Body twist and its time derivative.
  std::shared_ptr<const Expr<Tangent<SE3d>>> m_v_S;
  std::shared_ptr<const Expr<Tangent<SE3d>>> m_a_S;
  /// @brief Sensor calibration expressions.
  std::shared_ptr<const Expr<Tangent<Vec3d>>> m_bias;
  std::shared_ptr<const Expr<Tangent<Vec3d>>> m_scaling;
  std::shared_ptr<const Expr<Tangent<Vec6d>>> m_cross_sensitivity;
};

}  // namespace smooth::calib
