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
  struct Config
  {
    BOOST_HANA_DEFINE_STRUCT(
      Config,
      (Sensor::Config, base),
      /// @brief Name of a scalar expression representing magnetic inclination in the world frame
      (std::string, inclination));
  };

  using Sensor::Sensor;

  /// @brief Constructor.
  Magnetometer(const Config & config, const FactoryArg & args);

public:
  std::shared_ptr<Expr<double>> inclination_;
};

}  // namespace smooth::calib
