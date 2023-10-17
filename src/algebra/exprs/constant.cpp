// Copyright (C) 2023 Petter Nilsson. MIT License.

#include <ezconfig/yaml.hpp>
#include <ezconfig/yaml_types/eigen.hpp>
#include <ezconfig/yaml_types/smooth.hpp>
#include <smooth/lie_groups.hpp>
#include <smooth/se2.hpp>
#include <smooth/se3.hpp>

#include "smooth/calib/algebra/exprs/constant_impl.hpp"
#include "smooth/calib/types.hpp"

using namespace smooth::calib;

CALIB_EXPR_REGISTER("!const_expr_scalar", ConstantExpr<double>, double);
CALIB_EXPR_REGISTER("!const_expr_vec1", ConstantExpr<Vec1d>, Vec1d);
CALIB_EXPR_REGISTER("!const_expr_vec2", ConstantExpr<Vec2d>, Vec2d);
CALIB_EXPR_REGISTER("!const_expr_vec3", ConstantExpr<Vec3d>, Vec3d);
CALIB_EXPR_REGISTER("!const_expr_vec4", ConstantExpr<Vec4d>, Vec4d);
CALIB_EXPR_REGISTER("!const_expr_vec5", ConstantExpr<Vec5d>, Vec5d);
CALIB_EXPR_REGISTER("!const_expr_vec6", ConstantExpr<Vec6d>, Vec6d);
CALIB_EXPR_REGISTER("!const_expr_vecx", ConstantExpr<VecXd>, VecXd);
CALIB_EXPR_REGISTER("!const_expr_so2", ConstantExpr<smooth::SO2d>, smooth::SO2d);
CALIB_EXPR_REGISTER("!const_expr_se2", ConstantExpr<smooth::SE2d>, smooth::SE2d);
CALIB_EXPR_REGISTER("!const_expr_so3", ConstantExpr<smooth::SO3d>, smooth::SO3d);
CALIB_EXPR_REGISTER("!const_expr_se3", ConstantExpr<smooth::SE3d>, smooth::SE3d);
