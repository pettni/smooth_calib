// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/sensors/three_axis_sensor.hpp"

#include "ezconfig/include/ezconfig/yaml_types/hana.hpp"
#include "ezconfig/include/ezconfig/yaml_types/stl.hpp"
#include "smooth/calib/expr/trajs/constant.hpp"

namespace smooth::calib {

ThreeAxisSensor::ThreeAxisSensor(const ThreeAxisSensor::Config & config, const FactoryArg & args)
    : Sensor(config.base, args)
{
  if (config.bias.has_value()) {
    bias_ = std::dynamic_pointer_cast<Traj<Vec3d>>(args.trajs.at(*config.bias));
  } else {
    bias_ = ConstantTraj<Vec3d>::CreateFromVal(Vec3d::Zero());
  }
  if (config.scaling.has_value()) {
    scaling_ = std::dynamic_pointer_cast<Traj<Vec3d>>(args.trajs.at(*config.scaling));
  } else {
    scaling_ = ConstantTraj<Vec3d>::CreateFromVal(Vec3d::Zero());
  }
  if (config.cross_sensitivity.has_value()) {
    cross_sensitivity_ = std::dynamic_pointer_cast<Traj<Vec6d>>(args.trajs.at(*config.cross_sensitivity));
  } else {
    cross_sensitivity_ = ConstantTraj<Vec6d>::CreateFromVal(Vec6d::Zero());
  }
}

}  // namespace smooth::calib

/// @brief Instantiate ThreeAxisSensor::Config yaml conversion
template struct YAML::convert<smooth::calib::ThreeAxisSensor::Config>;
