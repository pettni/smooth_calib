// Copyright (C) 2023 Petter Nilsson. MIT License.

#include <boost/hana/adapt_struct.hpp>
#include <ezconfig/yaml.hpp>
#include <ezconfig/yaml_types/eigen.hpp>
#include <ezconfig/yaml_types/hana.hpp>
#include <ezconfig/yaml_types/smooth.hpp>
#include <smooth/lie_groups.hpp>
#include <smooth/se2.hpp>
#include <smooth/se3.hpp>

#include "smooth/calib/algebra/exprs/product_impl.hpp"
#include "smooth/calib/types.hpp"

using namespace smooth::calib;

BOOST_HANA_ADAPT_STRUCT(ProductExprConfig, lhs, rhs);

#define REGISTER_PRODUCT(tag, type)                \
  template class smooth::calib::ProductExpr<type>; \
  CALIB_EXPR_REGISTER(tag, ProductExpr<type>, ProductExprConfig)

REGISTER_PRODUCT("!prod_expr_scalar", double);
REGISTER_PRODUCT("!prod_expr_vec1", Vec1d);
REGISTER_PRODUCT("!prod_expr_vec2", Vec2d);
REGISTER_PRODUCT("!prod_expr_vec3", Vec3d);
REGISTER_PRODUCT("!prod_expr_vec4", Vec4d);
REGISTER_PRODUCT("!prod_expr_vec5", Vec5d);
REGISTER_PRODUCT("!prod_expr_vec6", Vec6d);
REGISTER_PRODUCT("!prod_expr_vecx", VecXd);
REGISTER_PRODUCT("!prod_expr_so2", smooth::SO2d);
REGISTER_PRODUCT("!prod_expr_se2", smooth::SE2d);
REGISTER_PRODUCT("!prod_expr_so3", smooth::SO3d);
REGISTER_PRODUCT("!prod_expr_se3", smooth::SE3d);
