// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/sensors/dynamics.hpp"

namespace smooth::calib {

Dynamics::Dynamics(std::string name, int n_intr) : Sensor(std::move(name), n_intr)
{
  t_BS()->prior_std().setConstant(-1, n_intr);
}

}  // namespace smooth::calib
