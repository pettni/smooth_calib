// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/sensors/accelerometer.hpp"

namespace smooth::calib {

Accelerometer::Accelerometer(std::string name) : ThreeAxisSensor(std::move(name)) {}

}  // namespace smooth::calib
