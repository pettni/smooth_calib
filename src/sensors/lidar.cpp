// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/sensors/lidar.hpp"

#include <boost/hana/adapt_struct.hpp>

#include "ezconfig/include/ezconfig/yaml.hpp"
#include "ezconfig/include/ezconfig/yaml_types/hana.hpp"

namespace smooth::calib {

Lidar::Lidar(const Lidar::Config & config, const FactoryArg & args) : Sensor(config.base, args) {}

}  // namespace smooth::calib

CALIB_SENSOR_REGISTER("!lidar", smooth::calib::Lidar, smooth::calib::Lidar::Config);
