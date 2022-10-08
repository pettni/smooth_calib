// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "../../sensors/magnetometer.hpp"
#include "measurement.hpp"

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
class MagneticField : public Measurement
{
public:
  struct Config : public Measurement::Config
  {
    /// @brief Residual standard deviation
    Eigen::Vector3d stdev{};

    virtual std::vector<std::shared_ptr<Residual>>
    create_residuals(const std::chrono::nanoseconds t0, const DataMap & data, const SensorMap & sensors) const override;
  };
  /**
   * @brief Constructor.
   *
   * @param sensor Sensor that performed the measurement. Must have exactly 9 intrinsic parameters.
   * @param t_S time of measurement.
   * @param y measurement result (pixel location of landmark).
   * @param sqrt_inf square root information of measurement.
   */
  MagneticField(
    std::shared_ptr<const Magnetometer> sensor,
    double t_S             = 0,
    const VecXd & y        = VecXd::Zero(3),
    const MatXd & sqrt_inf = MatXd::Identity(3, 3));

  Eigen::VectorXd h(const EvalData & data) const override;
  std::optional<Eigen::MatrixXd> dh_dPS(const EvalData & data) const override;
  std::optional<Eigen::MatrixXd> dh_dintr(const EvalData & data) const override;
};

}  // namespace smooth::calib
