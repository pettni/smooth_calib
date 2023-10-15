// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/sensors/dynamics.hpp"

#include "smooth/calib/algebra/trajs/constant_impl.hpp"

namespace smooth::calib {

Dynamics::Dynamics(std::string name, int n_phi) : Sensor(std::move(name), nullptr, nullptr)
{
  t_WS_ = ConstantTraj<double>::CreateFromVal(0.);
  phi_  = Var<VecXd>::Create(VecXd::Zero(n_phi));
}

}  // namespace smooth::calib
