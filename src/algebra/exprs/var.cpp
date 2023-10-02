// Copyright (C) 2023 Petter Nilsson. MIT License.

#include <boost/hana/adapt_struct.hpp>
#include <ezconfig/yaml.hpp>
#include <ezconfig/yaml_types/eigen.hpp>
#include <ezconfig/yaml_types/hana.hpp>
#include <ezconfig/yaml_types/smooth.hpp>
#include <smooth/lie_groups.hpp>
#include <smooth/se2.hpp>
#include <smooth/se3.hpp>

#include "smooth/calib/algebra/exprs/var_impl.hpp"
#include "smooth/calib/types.hpp"

#define REGISTER_VAR(tag, type)                                                    \
  template class smooth::calib::Var<type>;                                         \
  BOOST_HANA_ADAPT_STRUCT(smooth::calib::Var<type>::Config, prior_val, prior_std); \
  EZ_YAML_REGISTER(smooth::calib::ExprBase, tag, smooth::calib::Var<type>, smooth::calib::Var<type>::Config);

using namespace smooth::calib;

REGISTER_VAR("!var_scalar", double);
REGISTER_VAR("!var_vec1", Vec1d);
REGISTER_VAR("!var_vec2", Vec2d);
REGISTER_VAR("!var_vec3", Vec3d);
REGISTER_VAR("!var_vec4", Vec4d);
REGISTER_VAR("!var_vec5", Vec5d);
REGISTER_VAR("!var_vec6", Vec6d);
REGISTER_VAR("!var_vecx", VecXd);
REGISTER_VAR("!var_so2", smooth::SO2d);
REGISTER_VAR("!var_se2", smooth::SE2d);
REGISTER_VAR("!var_so3", smooth::SO3d);
REGISTER_VAR("!var_se3", smooth::SE3d);
