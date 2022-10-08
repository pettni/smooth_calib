// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "three_axis_sensor.hpp"

namespace smooth::calib {

class Accelerometer : public ThreeAxisSensor
{
public:
  struct Config : public Sensor::Config
  {
    /// @brief Name of an SE3VariableConfig
    std::string frame{};
    /// @brief Name of a RnVariableConfig<1>
    std::optional<std::string> clock{};
    /// @brief Name of a ThreeAxisIntrinsicsVariableConfig
    std::string intrinsics{};

    std::shared_ptr<Sensor>
    create_sensor(const std::unordered_map<std::string, std::shared_ptr<VarBase>> & vars) const override;
  };

  /// @brief Constructor.
  Accelerometer(std::string name = "accelerometer");
};

}  // namespace smooth::calib
