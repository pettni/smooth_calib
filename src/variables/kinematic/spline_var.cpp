// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/variables/kinematic/spline_var.hpp"

#include "smooth/calib/variables/kinematic/detail/spline_var_impl.hpp"
#include "smooth/calib/types.hpp"

namespace smooth::calib {

template class SplineVar<double, 3>;
template class SplineVar<double, 5>;

template class SplineVar<Vec2d, 3>;
template class SplineVar<Vec2d, 5>;

template class SplineVar<Vec3d, 3>;
template class SplineVar<Vec3d, 5>;

template class SplineVar<SE3d, 3>;
template class SplineVar<SE3d, 5>;

}  // namespace smooth::calib
