// Copyright (C) 2023 Petter Nilsson. MIT License.

#include "smooth/calib/expr/exprs/constant.hpp"

#include <ezconfig/yaml.hpp>
#include <ezconfig/yaml_types/eigen.hpp>
#include <ezconfig/yaml_types/smooth.hpp>
#include <smooth/lie_groups.hpp>
#include <smooth/se2.hpp>
#include <smooth/se3.hpp>

#include "smooth/calib/expr/exprs/detail/constant_impl.hpp"

#define REGISTER_CEXPR(tag, type) \
  EZ_YAML_REGISTER(smooth::calib::ExprBase, tag, smooth::calib::ConstantExpr<type>, type);

REGISTER_CEXPR("!const_expr_scalar", double);
REGISTER_CEXPR("!const_expr_vec2", Eigen::Vector2d);
REGISTER_CEXPR("!const_expr_vec3", Eigen::Vector3d);
REGISTER_CEXPR("!const_expr_vec4", Eigen::Vector4d);
REGISTER_CEXPR("!const_expr_vecx", Eigen::VectorXd);
REGISTER_CEXPR("!const_expr_so2", smooth::SO2d);
REGISTER_CEXPR("!const_expr_se2", smooth::SE2d);
REGISTER_CEXPR("!const_expr_so3", smooth::SO3d);
REGISTER_CEXPR("!const_expr_se3", smooth::SE3d);
