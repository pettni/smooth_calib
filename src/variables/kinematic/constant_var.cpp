// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/variables/kinematic/constant_var.hpp"

#include "smooth/calib/variables/kinematic/detail/constant_var.hpp"

namespace smooth::calib {

template class ConstantVar<double>;
template class ConstantVar<Vec2d>;
template class ConstantVar<Vec3d>;
template class ConstantVar<SE3d>;

}  // namespace smooth::calib
