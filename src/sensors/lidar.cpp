// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/sensors/lidar.hpp"

namespace smooth::calib {

Lidar::Lidar(std::string name) : Sensor(std::move(name), 0) {}

}  // namespace smooth::calib
