// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "../sensors/magnetometer.hpp"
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
      (std::string, magnetometer));
  };

  /**
   * @brief Constructor.
   *
   * @param sensor Sensor that performed the measurement. Must have exactly 9 intrinsic parameters.
   * @param t_S time of measurement.
   * @param y measurement result (pixel location of landmark).
   * @param sqrt_inf square root information of measurement.
   */
  MagneticFieldResidual(
    const std::shared_ptr<const Magnetometer> & sensor,
    double t_S             = 0,
    const Vec3d & y        = Vec3d::Zero(),
    const Mat3d & sqrt_inf = Mat3d::Identity());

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
