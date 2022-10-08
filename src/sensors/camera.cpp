// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/sensors/camera.hpp"

namespace smooth::calib {

Camera::Camera(std::string name) : Sensor(std::move(name), 9)
{
  Fx(intr()->prior_val()) = 1.;
  Fy(intr()->prior_val()) = 1.;
}

std::shared_ptr<Sensor> Camera::Config::create_sensor(const VariableMap & vars) const
{
  std::shared_ptr<Sensor> sensor = std::make_shared<Camera>();
  set_frame_var(sensor, frame, vars);
  set_clock_var(sensor, clock, vars);
  set_intr_var(sensor, intrinsics, vars);
  return sensor;
}

std::shared_ptr<VarBase> PinholeIntrinsicsVariableConfig::create_variable() const
{
  Eigen::VectorXd prior(9), stdev(9);
  prior << camera_matrix.prior, distortion.prior;
  stdev << camera_matrix.stdev, distortion.stdev;
  return Var<VecXd>::Create(prior, stdev);
}

}  // namespace smooth::calib
