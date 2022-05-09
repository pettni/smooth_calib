// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "sensor.hpp"

namespace smooth::calib {

class Lidar : public Sensor
{
public:
  /// @brief Constructor.
  Lidar(std::string name = "lidar");
};

}  // namespace smooth::calib
