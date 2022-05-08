// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "three_axis_sensor.hpp"

namespace smooth::calib {

class Gyro : public ThreeAxisSensor
{
public:
  /// @brief Constructor.
  Gyro(std::string name = "gyro");
};

}  // namespace smooth::calib
