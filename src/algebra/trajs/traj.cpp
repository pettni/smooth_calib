// Copyright (C) 2023 Petter Nilsson. MIT License.

#include <smooth/lie_groups.hpp>
#include <smooth/se2.hpp>
#include <smooth/se3.hpp>

#include "smooth/calib/algebra/trajs/traj_impl.hpp"
#include "smooth/calib/types.hpp"

namespace smooth::calib {

template class Traj<double>;
template class Traj<Vec1d>;
template class Traj<Vec2d>;
template class Traj<Vec3d>;
template class Traj<Vec4d>;
template class Traj<Vec5d>;
template class Traj<Vec6d>;
template class Traj<VecXd>;
template class Traj<smooth::SO2d>;
template class Traj<smooth::SE2d>;
template class Traj<smooth::SO3d>;
template class Traj<smooth::SE3d>;

}  // namespace smooth::calib
