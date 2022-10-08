// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "sensor.hpp"

namespace smooth::calib {

class Lidar : public Sensor
{
public:
  struct Config : public Sensor::Config
  {
    /// @brief Name of an SE3VariableConfig
    std::string frame{};
    /// @brief Name of a RnVariableConfig<1>
    std::optional<std::string> clock{};

    std::shared_ptr<Sensor> create_sensor(const VariableMap & vars) const override;
  };

  /// @brief Constructor.
  Lidar(std::string name = "lidar");
};

}  // namespace smooth::calib
