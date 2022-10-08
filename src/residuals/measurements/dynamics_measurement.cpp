// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/residuals/measurements/dynamics_measurement.hpp"

namespace smooth::calib {

DynamicsMeasurement::DynamicsMeasurement(std::shared_ptr<const Dynamics> sensor, double t_B, const Mat6d & sqrt_inf)
    : Measurement(std::move(sensor), t_B, Vec6d::Zero(), sqrt_inf)
{}

VecXd DynamicsMeasurement::h(const EvalData & data) const
{
  auto dynamics = std::dynamic_pointer_cast<const Dynamics>(sensor());
  return data.kin.a_S - dynamics->f(data.kin.t_S, data.kin.P_WS, data.kin.v_S, data.intr);
}

std::optional<MatXd> DynamicsMeasurement::dh_dPS(const EvalData & data) const
{
  auto dynamics = std::dynamic_pointer_cast<const Dynamics>(sensor());
  return -dynamics->df_dx(data.kin.t_S, data.kin.P_WS, data.kin.v_S, data.intr);
}

std::optional<MatXd> DynamicsMeasurement::dh_dvS(const EvalData & data) const
{
  auto dynamics = std::dynamic_pointer_cast<const Dynamics>(sensor());
  return -dynamics->df_dv(data.kin.t_S, data.kin.P_WS, data.kin.v_S, data.intr);
}

std::optional<MatXd> DynamicsMeasurement::dh_daS(const EvalData &) const { return MatXd::Identity(6, 6); }

std::optional<MatXd> DynamicsMeasurement::dh_dintr(const EvalData & data) const
{
  auto dynamics = std::dynamic_pointer_cast<const Dynamics>(sensor());
  return -dynamics->df_dphi(data.kin.t_S, data.kin.P_WS, data.kin.v_S, data.intr);
}

}  // namespace smooth::calib
