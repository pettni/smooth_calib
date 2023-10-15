// Copyright (C) 2023 Petter Nilsson. MIT License.

#include <smooth/lie_groups.hpp>
#include <smooth/se2.hpp>
#include <smooth/se3.hpp>

#include "smooth/calib/algebra/exprs/expr_impl.hpp"
#include "smooth/calib/types.hpp"

namespace smooth::calib {

template class Expr<double>;
template class Expr<Vec1d>;
template class Expr<Vec2d>;
template class Expr<Vec3d>;
template class Expr<Vec4d>;
template class Expr<Vec5d>;
template class Expr<Vec6d>;
template class Expr<VecXd>;
template class Expr<smooth::SO2d>;
template class Expr<smooth::SE2d>;
template class Expr<smooth::SO3d>;
template class Expr<smooth::SE3d>;

}  // namespace smooth::calib
