// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "../../sensors/dynamics.hpp"
#include "measurement.hpp"

namespace smooth::calib {

/**
 * @brief Acceleration "measurement" from a dynamics "sensor".
 *
 * While not a physical measurement, a dynamical model fits well into the \p Sensor/ \p Measurement
 * concepts: the dynamics are a function of the kinematic state and intrinsic parameters. The
 * "measurement" function is:
 *
 *   h(x, v, a, intr) = a - f(t, x, v, intr)
 *
 * The "measured" value is set to zero, so that the residual is the same:
 *
 *   r(x, v, a, intr) = h(x, v, a, intr).
 */
class DynamicsMeasurement : public Measurement
{
public:
  /**
   * @brief Constructor.
   *
   * @param sensor Dynamics model.
   * @param t time of evaluation.
   * @param sqrt_inf square root information of measurement.
   */
  DynamicsMeasurement(
    std::shared_ptr<const Dynamics> sensor,
    double t               = 0,
    const MatXd & sqrt_inf = MatXd::Identity(6, 6));

  VecXd h(const EvalData & data) const override;
  std::optional<MatXd> dh_dPS(const EvalData & data) const override;
  std::optional<MatXd> dh_dvS(const EvalData & data) const override;
  std::optional<MatXd> dh_daS(const EvalData & data) const override;
  std::optional<MatXd> dh_dintr(const EvalData & data) const override;
};

}  // namespace smooth::calib
