// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "../../sensors/dynamics.hpp"
#include "measurement.hpp"

namespace smooth::calib {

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
