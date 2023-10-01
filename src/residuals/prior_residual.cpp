// Copyright (C) 2023 Petter Nilsson. MIT License.

#include "smooth/calib/residuals/prior_residual.hpp"

#include <ezconfig/yaml_types/eigen.hpp>
#include <ezconfig/yaml_types/hana.hpp>
#include <ezconfig/yaml_types/smooth.hpp>
#include <ezconfig/yaml_types/stl.hpp>
#include <smooth/lie_groups.hpp>
#include <smooth/se2.hpp>
#include <smooth/se3.hpp>
#include <yaml-cpp/yaml.h>

#include "smooth/calib/residuals/detail/prior_residual_impl.hpp"

#define CALIB_PRIOR_RESIDUAL_REGISTER(tag, type)                                         \
  BOOST_HANA_ADAPT_STRUCT(smooth::calib::PriorResidual<type>::Config, expr, prior, std); \
  CALIB_RESIDUAL_REGISTER(tag, smooth::calib::PriorResidual<type>)

CALIB_PRIOR_RESIDUAL_REGISTER("!prior_scalar", double);
CALIB_PRIOR_RESIDUAL_REGISTER("!prior_vec2", Eigen::Vector2d);
CALIB_PRIOR_RESIDUAL_REGISTER("!prior_vec3", Eigen::Vector3d);
CALIB_PRIOR_RESIDUAL_REGISTER("!prior_vec4", Eigen::Vector4d);
CALIB_PRIOR_RESIDUAL_REGISTER("!prior_vecx", Eigen::VectorXd);
CALIB_PRIOR_RESIDUAL_REGISTER("!prior_so2", smooth::SO2d);
CALIB_PRIOR_RESIDUAL_REGISTER("!prior_se2", smooth::SE2d);
CALIB_PRIOR_RESIDUAL_REGISTER("!prior_so3", smooth::SO3d);
CALIB_PRIOR_RESIDUAL_REGISTER("!prior_se3", smooth::SE3d);
