// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/sensors/gyro.hpp"

#include "ezconfig/include/ezconfig/yaml.hpp"

CALIB_SENSOR_REGISTER("!gyro", smooth::calib::Gyro, smooth::calib::ThreeAxisSensor::Config);
