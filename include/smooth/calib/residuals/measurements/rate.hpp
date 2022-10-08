// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "../../sensors/gyro.hpp"
#include "measurement.hpp"

namespace smooth::calib {

/**
 * @brief Rate measurement from a gyro sensor.
 */
class Rate : public Measurement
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
  Rate(
    std::shared_ptr<const Gyro> sensor,
    double t_S             = 0,
    const VecXd & y        = VecXd::Zero(3),
    const MatXd & sqrt_inf = MatXd::Identity(3, 3));

  Eigen::VectorXd h(const EvalData & data) const override;
  std::optional<Eigen::MatrixXd> dh_dvS(const EvalData & data) const override;
  std::optional<Eigen::MatrixXd> dh_dintr(const EvalData & data) const override;
};

}  // namespace smooth::calib
