// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/sensors/magnetometer.hpp"

namespace smooth::calib {

Magnetometer::Magnetometer(std::string name) : Sensor(std::move(name), 1) {}

std::shared_ptr<Sensor> Magnetometer::Config::create_sensor(const VariableMap & vars) const
{
  std::shared_ptr<Sensor> sensor = std::make_shared<Magnetometer>();
  set_frame_var(sensor, frame, vars);
  set_clock_var(sensor, clock, vars);
  set_intr_var(sensor, inclination, vars);
  return sensor;
}

}  // namespace smooth::calib
