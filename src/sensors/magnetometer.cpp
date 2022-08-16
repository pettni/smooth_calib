// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/sensors/magnetometer.hpp"

namespace smooth::calib {

Magnetometer::Magnetometer(std::string name) : Sensor(std::move(name), 1) {}

}  // namespace smooth::calib
