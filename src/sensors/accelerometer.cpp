// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/sensors/accelerometer.hpp"

namespace smooth::calib {

Accelerometer::Accelerometer(std::string name) : ThreeAxisSensor(std::move(name)) {}

std::shared_ptr<Sensor> Accelerometer::Config::create_sensor(const VariableMap & vars) const
{
  std::shared_ptr<Sensor> sensor = std::make_shared<Accelerometer>();
  set_frame_var(sensor, frame, vars);
  set_clock_var(sensor, clock, vars);
  set_intr_var(sensor, intrinsics, vars);
  return sensor;
}

}  // namespace smooth::calib
