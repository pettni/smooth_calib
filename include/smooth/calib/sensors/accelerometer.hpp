// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "three_axis_sensor.hpp"

namespace smooth::calib {

class Accelerometer : public ThreeAxisSensor
{
public:
  using ThreeAxisSensor::Config;
  using ThreeAxisSensor::ThreeAxisSensor;
};

}  // namespace smooth::calib
