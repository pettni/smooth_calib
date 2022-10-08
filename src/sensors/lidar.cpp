// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/sensors/lidar.hpp"

namespace smooth::calib {

Lidar::Lidar(std::string name) : Sensor(std::move(name), 0) {}

std::shared_ptr<Sensor> Lidar::Config::create_sensor(const VariableMap & vars) const
{
  std::shared_ptr<Sensor> sensor = std::make_shared<Lidar>();
  set_frame_var(sensor, frame, vars);
  set_clock_var(sensor, clock, vars);
  return sensor;
}

}  // namespace smooth::calib
