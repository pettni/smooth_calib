// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/sensors/accelerometer.hpp"

#include "ezconfig/include/ezconfig/yaml.hpp"

CALIB_SENSOR_REGISTER("!accelerometer", smooth::calib::Accelerometer, smooth::calib::ThreeAxisSensor::Config);
