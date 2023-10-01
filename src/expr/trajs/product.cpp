// Copyright (C) 2023 Petter Nilsson. MIT License.

#include "smooth/calib/expr/trajs/product.hpp"

#include <boost/hana/adapt_struct.hpp>
#include <ezconfig/yaml.hpp>
#include <ezconfig/yaml_types/hana.hpp>
#include <ezconfig/yaml_types/stl.hpp>
#include <smooth/lie_groups.hpp>
#include <smooth/se2.hpp>
#include <smooth/se3.hpp>

#include "smooth/calib/expr/trajs/detail/product_impl.hpp"

using namespace smooth::calib;

BOOST_HANA_ADAPT_STRUCT(ProductTrajConfig, name, lhs, rhs);

CALIB_TRAJ_REGISTER("!prod_traj_scalar", ProductTraj<double>, ProductTrajConfig);
CALIB_TRAJ_REGISTER("!prod_traj_vec2", ProductTraj<Eigen::Vector2d>, ProductTrajConfig);
CALIB_TRAJ_REGISTER("!prod_traj_vec3", ProductTraj<Eigen::Vector3d>, ProductTrajConfig);
CALIB_TRAJ_REGISTER("!prod_traj_vec4", ProductTraj<Eigen::Vector4d>, ProductTrajConfig);
CALIB_TRAJ_REGISTER("!prod_traj_vecx", ProductTraj<Eigen::VectorXd>, ProductTrajConfig);
CALIB_TRAJ_REGISTER("!prod_traj_so2", ProductTraj<smooth::SO2d>, ProductTrajConfig);
CALIB_TRAJ_REGISTER("!prod_traj_se2", ProductTraj<smooth::SE2d>, ProductTrajConfig);
CALIB_TRAJ_REGISTER("!prod_traj_so3", ProductTraj<smooth::SO3d>, ProductTrajConfig);
CALIB_TRAJ_REGISTER("!prod_traj_se3", ProductTraj<smooth::SE3d>, ProductTrajConfig);
