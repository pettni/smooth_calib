// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "sensor.hpp"

namespace smooth::calib {

/**
 * @brief Magnetometer sensor.
 *
 * Has one intrinsic parameter delta---the magnetic field inclination angle.
 */
class Magnetometer : public Sensor
{
public:
  struct Config : public Sensor::Config
  {
    /// @brief Name of an SE3VariableConfig
    std::string frame{};
    /// @brief Name of a RnVariableConfig<1>
    std::optional<std::string> clock{};
    /// @brief Name of a RnVariableConfig<-1>
    std::string inclination{};

    std::shared_ptr<Sensor> create_sensor(const VariableMap & vars) const override;
  };

  /// @brief Constructor.
  Magnetometer(std::string name = "magnetometer");

  /**
   * @brief Magnetic inclination angle.
   */
  static auto InclinationAngle(MaybeConstRn auto & intr)
  {
    if (intr.size() != 1) { throw std::out_of_range("Magnetometer intrinsices must be exactly 1 long"); }
    return intr.x();
  }
};

}  // namespace smooth::calib
