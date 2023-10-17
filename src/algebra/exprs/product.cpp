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

CALIB_EXPR_REGISTER("!prod_expr_scalar", ProductExpr<double>, ProductExprConfig);
CALIB_EXPR_REGISTER("!prod_expr_vec1", ProductExpr<Vec1d>, ProductExprConfig);
CALIB_EXPR_REGISTER("!prod_expr_vec2", ProductExpr<Vec2d>, ProductExprConfig);
CALIB_EXPR_REGISTER("!prod_expr_vec3", ProductExpr<Vec3d>, ProductExprConfig);
CALIB_EXPR_REGISTER("!prod_expr_vec4", ProductExpr<Vec4d>, ProductExprConfig);
CALIB_EXPR_REGISTER("!prod_expr_vec5", ProductExpr<Vec5d>, ProductExprConfig);
CALIB_EXPR_REGISTER("!prod_expr_vec6", ProductExpr<Vec6d>, ProductExprConfig);
CALIB_EXPR_REGISTER("!prod_expr_vecx", ProductExpr<VecXd>, ProductExprConfig);
CALIB_EXPR_REGISTER("!prod_expr_so2", ProductExpr<smooth::SO2d>, ProductExprConfig);
CALIB_EXPR_REGISTER("!prod_expr_se2", ProductExpr<smooth::SE2d>, ProductExprConfig);
CALIB_EXPR_REGISTER("!prod_expr_so3", ProductExpr<smooth::SO3d>, ProductExprConfig);
CALIB_EXPR_REGISTER("!prod_expr_se3", ProductExpr<smooth::SE3d>, ProductExprConfig);
