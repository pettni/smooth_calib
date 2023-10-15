// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "smooth/calib/sensors/magnetometer.hpp"
#include "residual.hpp"

namespace smooth::calib {

/**
 * @brief Magnetic field measurement from a magnetometer in the ENU frame.
 *
 * Measurement model:
 * \f[
 *   y = R_{SW} * \begin{bmatrix} 0 \ cos(\delta) \ sin(\delta) \end{bmatrix} + \mathcal N(0,
 * \Sigma). \f]
 *
 * The angle is
 *  - 0 at the equator
 *  - -pi/2 at the magnetic north pole (pointing down)
 *  - pi/2 at the magnetic south pole (pointing up)
 */
class MagneticFieldResidual : public Residual
{
public:
  struct Config
  {
    BOOST_HANA_DEFINE_STRUCT(
      Config,
      /// @brief Name of sensor
      (std::string, magnetometer),
      /// @brief Name of dataset.
      (std::string, dataset),
      /// @brief Square root information diagonal.
      (Vec3d, sqrt_inf));
  };

  /**
   * @brief Constructor.
   *
   * @param magnetometer Sensor that performed the measurement.
   * @param t_S time of measurement.
   * @param y measurement result.
   * @param sqrt_inf square root information of measurement.
   */
  MagneticFieldResidual(
    const std::shared_ptr<const Magnetometer> & magnetometer,
    double t_S             = 0,
    const Vec3d & y        = Vec3d::Zero(),
    const Mat3d & sqrt_inf = Mat3d::Identity());

  /**
   * @brief Create from config.
   */
  static std::vector<std::unique_ptr<Residual>> Create(const Config & config, const Residual::FactoryArg & args);

  Eigen::Index dof() const override;

protected:
  void eval_impl(Eigen::VectorXd & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das)
    const override;

private:
  /// @brief Measurement result
  Eigen::Vector3d m_y{};
  /// @brief Measurement square root information.
  Eigen::Matrix3d m_sqrt_inf{Eigen::Matrix3d::Identity()};
  /// @brief Sensor pose in body frame.
  std::shared_ptr<const Expr<SE3d>> m_P_WS;
  /// @brief Sensor
  std::shared_ptr<const Magnetometer> m_sensor;
};

}  // namespace smooth::calib
