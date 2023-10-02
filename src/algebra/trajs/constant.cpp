// Copyright (C) 2023 Petter Nilsson. MIT License.

#include <boost/hana/adapt_struct.hpp>
#include <ezconfig/yaml.hpp>
#include <ezconfig/yaml_types/hana.hpp>
#include <ezconfig/yaml_types/stl.hpp>
#include <smooth/lie_groups.hpp>
#include <smooth/se2.hpp>
#include <smooth/se3.hpp>

#include "smooth/calib/algebra/trajs/constant_impl.hpp"
#include "smooth/calib/types.hpp"

#define REGISTER_CTRAJ(tag, type)                   \
  template class smooth::calib::ConstantTraj<type>; \
  CALIB_TRAJ_REGISTER(tag, ConstantTraj<type>, ConstantTrajConfig)

using namespace smooth::calib;

BOOST_HANA_ADAPT_STRUCT(ConstantTrajConfig, name, expr);

REGISTER_CTRAJ("!const_traj_scalar", double);
REGISTER_CTRAJ("!const_traj_vec1", Vec1d);
REGISTER_CTRAJ("!const_traj_vec2", Vec2d);
REGISTER_CTRAJ("!const_traj_vec3", Vec3d);
REGISTER_CTRAJ("!const_traj_vec4", Vec4d);
REGISTER_CTRAJ("!const_traj_vec5", Vec5d);
REGISTER_CTRAJ("!const_traj_vec6", Vec6d);
REGISTER_CTRAJ("!const_traj_vecx", VecXd);
REGISTER_CTRAJ("!const_traj_so2", smooth::SO2d);
REGISTER_CTRAJ("!const_traj_se2", smooth::SE2d);
REGISTER_CTRAJ("!const_traj_so3", smooth::SO3d);
REGISTER_CTRAJ("!const_traj_se3", smooth::SE3d);
