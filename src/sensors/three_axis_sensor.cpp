// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/sensors/three_axis_sensor.hpp"

namespace smooth::calib {

ThreeAxisSensor::ThreeAxisSensor(std::string name) : Sensor(std::move(name), 12)
{
  // set scaling prior to identity
  scaling_prior_val().setIdentity();
}

Eigen::Ref<Eigen::Vector3d> ThreeAxisSensor::bias_prior_val() { return Bias(intr()->prior_val()); }

Eigen::Ref<Eigen::Vector3d> ThreeAxisSensor::scaling_prior_val()
{
  return Scaling(intr()->prior_val());
}

Eigen::Ref<Eigen::Vector<double, 6>> ThreeAxisSensor::cross_sensitivity_prior_val()
{
  return CrossSensitivity(intr()->prior_val());
}

Eigen::Ref<Eigen::Vector3d> ThreeAxisSensor::bias_prior_std() { return Bias(intr()->prior_std()); }

Eigen::Ref<Eigen::Vector3d> ThreeAxisSensor::scaling_prior_std()
{
  return Scaling(intr()->prior_std());
}

Eigen::Ref<Eigen::Vector<double, 6>> ThreeAxisSensor::cross_sensitivity_prior_std()
{
  return CrossSensitivity(intr()->prior_std());
}

}  // namespace smooth::calib
