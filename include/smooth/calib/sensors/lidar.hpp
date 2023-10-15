// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include "sensor.hpp"

namespace smooth::calib {

class Lidar : public Sensor
{
public:
  struct Config
  {
    BOOST_HANA_DEFINE_STRUCT(Config, (Sensor::Config, base));
  };

  using Sensor::Sensor;

  Lidar(const Config & config, const FactoryArg & args);
};

}  // namespace smooth::calib
