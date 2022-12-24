// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/residuals/kinematic_residual.hpp"

namespace smooth::calib {

KinematicResidual::KinematicResidual() = default;

KinematicResidual::KinematicResidual(double t0, double t1, double dt)
    : m_trajectory(std::make_shared<SplineVar<SE3d, 3>>(t0, t1, dt))
{}

KinematicResidual::KinematicResidual(std::shared_ptr<SplineVar<SE3d, 3>> trajectory)
    : m_trajectory(std::move(trajectory))
{}

std::shared_ptr<SplineVar<SE3d, 3>> KinematicResidual::trajectory() const { return m_trajectory; }

void KinematicResidual::set_trajectory(std::shared_ptr<SplineVar<SE3d, 3>> trajectory)
{
  m_trajectory = std::move(trajectory);
}

std::vector<const VarBase *> KinematicResidual::variables() const
{
  auto ret               = this->variables_nonkinematic();
  const auto & kin_vars  = m_trajectory->atomic_vars();
  const auto get_pointer = [](const auto & x) { return &x; };
  std::transform(kin_vars.begin(), kin_vars.end(), std::back_inserter(ret), get_pointer);
  return ret;
}

}  // namespace smooth::calib
