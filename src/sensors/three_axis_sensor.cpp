// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/sensors/three_axis_sensor.hpp"

namespace smooth::calib {

ThreeAxisSensor::ThreeAxisSensor(std::string name) : Sensor(std::move(name), 12)
{
  // set scaling prior to identity
  scaling_prior_val().setOnes();
}

Eigen::Ref<Eigen::Vector3d> ThreeAxisSensor::bias_prior_val() { return Bias(intr()->prior_val()); }

Eigen::Ref<Eigen::Vector3d> ThreeAxisSensor::scaling_prior_val() { return Scaling(intr()->prior_val()); }

Eigen::Ref<Eigen::Vector<double, 6>> ThreeAxisSensor::cross_sensitivity_prior_val()
{
  return CrossSensitivity(intr()->prior_val());
}

Eigen::Ref<Eigen::Vector3d> ThreeAxisSensor::bias_prior_std() { return Bias(intr()->prior_std()); }

Eigen::Ref<Eigen::Vector3d> ThreeAxisSensor::scaling_prior_std() { return Scaling(intr()->prior_std()); }

Eigen::Ref<Eigen::Vector<double, 6>> ThreeAxisSensor::cross_sensitivity_prior_std()
{
  return CrossSensitivity(intr()->prior_std());
}

std::shared_ptr<VarBase> ThreeAxisSensor::IntrinsicsVariableConfig::create_variable() const
{
  Eigen::VectorXd prior(12), stdev(12);
  ThreeAxisSensor::Bias(prior)             = bias.prior;
  ThreeAxisSensor::Scaling(prior)          = scaling.prior;
  ThreeAxisSensor::CrossSensitivity(prior) = cross_sensitivity.prior;
  ThreeAxisSensor::Bias(stdev)             = bias.stdev;
  ThreeAxisSensor::Scaling(stdev)          = scaling.stdev;
  ThreeAxisSensor::CrossSensitivity(stdev) = cross_sensitivity.stdev;
  return Var<VecXd>::Create(prior, stdev);
}

}  // namespace smooth::calib
