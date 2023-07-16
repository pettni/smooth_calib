// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/sensors/magnetometer.hpp"

#include "ezconfig/include/ezconfig/yaml.hpp"
#include "ezconfig/include/ezconfig/yaml_types/hana.hpp"

namespace smooth::calib {

Magnetometer::Magnetometer(const Magnetometer::Config & config, const FactoryArg & args) : Sensor(config.base, args)
{
  inclination_ = std::dynamic_pointer_cast<Expr<double>>(args.exprs.at(config.inclination));

  if (inclination_ == nullptr) {
    throw std::runtime_error(fmt::format(
      "Magnetometer '{}': 'inclination' wrong type, expected scalar", config.base.name, config.inclination));
  }
}

}  // namespace smooth::calib

CALIB_SENSOR_REGISTER("!magnetometer", smooth::calib::Magnetometer, smooth::calib::Magnetometer::Config);
