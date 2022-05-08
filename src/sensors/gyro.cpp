// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/sensors/gyro.hpp"

namespace smooth::calib {

Gyro::Gyro(std::string name) : ThreeAxisSensor(std::move(name)) {}

}  // namespace smooth::calib
