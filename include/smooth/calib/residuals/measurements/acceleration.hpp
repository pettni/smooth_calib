// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "../../sensors/accelerometer.hpp"
#include "measurement.hpp"

namespace smooth::calib {

/**
 * @brief Acceleration measurement from an accelerometer.
 */
class Acceleration : public Measurement
{
public:
  struct Config : public Measurement::Config
  {
    /// @brief Residual standard deviation
    Eigen::Vector3d stdev{};
    /// @brief Gravity acceleration.
    double g{9.81};

    virtual std::vector<std::shared_ptr<Residual>>
    create_residuals(const std::chrono::nanoseconds t0, const DataMap & data, const SensorMap & sensors) const override;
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
  Acceleration(
    std::shared_ptr<const Accelerometer> sensor,
    double t_S             = 0,
    const Vec3d & y        = Vec3d::Zero(3),
    const Mat3d & sqrt_inf = Mat3d::Identity(3, 3),
    double g               = 9.81);

  /**
   * @brief Access acceleration.
   */
  double g() const;

  Eigen::VectorXd h(const EvalData & data) const override;
  std::optional<Eigen::MatrixXd> dh_dPS(const EvalData & data) const override;
  std::optional<Eigen::MatrixXd> dh_daS(const EvalData & data) const override;
  std::optional<Eigen::MatrixXd> dh_dintr(const EvalData & data) const override;

private:
  double m_g;
};

}  // namespace smooth::calib
