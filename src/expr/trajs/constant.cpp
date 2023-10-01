// Copyright (C) 2023 Petter Nilsson. MIT License.

#include "smooth/calib/expr/trajs/constant.hpp"

#include <boost/hana/adapt_struct.hpp>
#include <ezconfig/yaml.hpp>
#include <ezconfig/yaml_types/hana.hpp>
#include <ezconfig/yaml_types/stl.hpp>
#include <smooth/lie_groups.hpp>
#include <smooth/se2.hpp>
#include <smooth/se3.hpp>

#include "smooth/calib/expr/trajs/detail/constant_impl.hpp"

using namespace smooth::calib;

BOOST_HANA_ADAPT_STRUCT(ConstantTrajConfig, name, expr);

CALIB_TRAJ_REGISTER("!const_traj_scalar", ConstantTraj<double>, ConstantTrajConfig);
CALIB_TRAJ_REGISTER("!const_traj_vec2", ConstantTraj<Eigen::Vector2d>, ConstantTrajConfig);
CALIB_TRAJ_REGISTER("!const_traj_vec3", ConstantTraj<Eigen::Vector3d>, ConstantTrajConfig);
CALIB_TRAJ_REGISTER("!const_traj_vec4", ConstantTraj<Eigen::Vector4d>, ConstantTrajConfig);
CALIB_TRAJ_REGISTER("!const_traj_vecx", ConstantTraj<Eigen::VectorXd>, ConstantTrajConfig);
CALIB_TRAJ_REGISTER("!const_traj_so2", ConstantTraj<smooth::SO2d>, ConstantTrajConfig);
CALIB_TRAJ_REGISTER("!const_traj_se2", ConstantTraj<smooth::SE2d>, ConstantTrajConfig);
CALIB_TRAJ_REGISTER("!const_traj_so3", ConstantTraj<smooth::SO3d>, ConstantTrajConfig);
CALIB_TRAJ_REGISTER("!const_traj_se3", ConstantTraj<smooth::SE3d>, ConstantTrajConfig);
