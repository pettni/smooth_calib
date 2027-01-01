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

#define REGISTER_CONSTANT(tag, type)                                                           \
  template class smooth::calib::ConstantExpr<type>;                                            \
  template std::shared_ptr<const Expr<type>> smooth::calib::gIdentityExpr<type>(Eigen::Index); \
  CALIB_EXPR_REGISTER(tag, ConstantExpr<type>, type)

REGISTER_CONSTANT("!const_expr_scalar", double);
REGISTER_CONSTANT("!const_expr_vec1", Vec1d);
REGISTER_CONSTANT("!const_expr_vec2", Vec2d);
REGISTER_CONSTANT("!const_expr_vec3", Vec3d);
REGISTER_CONSTANT("!const_expr_vec4", Vec4d);
REGISTER_CONSTANT("!const_expr_vec5", Vec5d);
REGISTER_CONSTANT("!const_expr_vec6", Vec6d);
REGISTER_CONSTANT("!const_expr_vecx", VecXd);
REGISTER_CONSTANT("!const_expr_so2", smooth::SO2d);
REGISTER_CONSTANT("!const_expr_se2", smooth::SE2d);
REGISTER_CONSTANT("!const_expr_so3", smooth::SO3d);
REGISTER_CONSTANT("!const_expr_se3", smooth::SE3d);
