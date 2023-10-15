// Copyright (C) 2023 Petter Nilsson. MIT License.

#include <ezconfig/yaml.hpp>
#include <ezconfig/yaml_types/eigen.hpp>
#include <ezconfig/yaml_types/smooth.hpp>
#include <smooth/lie_groups.hpp>
#include <smooth/se2.hpp>
#include <smooth/se3.hpp>

#include "smooth/calib/algebra/exprs/constant_impl.hpp"
#include "smooth/calib/types.hpp"

#define REGISTER_CEXPR(tag, type)                   \
  template class smooth::calib::ConstantExpr<type>; \
  EZ_YAML_REGISTER(smooth::calib::ExprBase, tag, smooth::calib::ConstantExpr<type>, type);

using namespace smooth::calib;

REGISTER_CEXPR("!const_expr_scalar", double);
REGISTER_CEXPR("!const_expr_vec1", Vec1d);
REGISTER_CEXPR("!const_expr_vec2", Vec2d);
REGISTER_CEXPR("!const_expr_vec3", Vec3d);
REGISTER_CEXPR("!const_expr_vec4", Vec4d);
REGISTER_CEXPR("!const_expr_vec5", Vec5d);
REGISTER_CEXPR("!const_expr_vec6", Vec6d);
REGISTER_CEXPR("!const_expr_vecx", VecXd);
REGISTER_CEXPR("!const_expr_so2", smooth::SO2d);
REGISTER_CEXPR("!const_expr_se2", smooth::SE2d);
REGISTER_CEXPR("!const_expr_so3", smooth::SO3d);
REGISTER_CEXPR("!const_expr_se3", smooth::SE3d);
