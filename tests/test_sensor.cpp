// Copyright (C) 2023 Petter Nilsson. MIT License.

#include <boost/hana/adapt_struct.hpp>
#include <gtest/gtest.h>
#include <smooth/calib/algebra/exprs/constant_impl.hpp>
#include <smooth/calib/algebra/trajs/constant.hpp>
#include <smooth/calib/sensors/sensor.hpp>
#include <yaml-cpp/yaml.h>

#include "smooth/calib/sensors/gyro.hpp"

using namespace smooth;
using namespace smooth::calib;

namespace {

TEST(Factory, Lidar)
{
  std::string yaml_data = R"(
!lidar
base:
  name: MyLidar
  P_WS: lidar_pose
  t_WS:
)";

  auto yaml = YAML::Load(yaml_data);

  std::unordered_map<std::string, std::shared_ptr<ExprBase>> exprs;
  std::unordered_map<std::string, std::shared_ptr<TrajBase>> trajs;
  Sensor::FactoryArg args{
    .exprs = exprs,
    .trajs = trajs,
  };

  trajs["lidar_pose"] = ConstantTraj<SE3d>::CreateFromExpr(ConstantExpr<SE3d>::Create(smooth::SE3d::Identity()));

  auto sensor = Sensor::Create(yaml, args);
  ASSERT_NE(sensor.get(), nullptr);
  ASSERT_EQ(sensor->name_, "MyLidar");
  ASSERT_EQ(sensor->P_WS_.get(), trajs["lidar_pose"].get());

  const auto desc = sensor->description();
  ASSERT_GE(desc.size(), 10);
}

TEST(Factory, Gyro)
{
  std::string yaml_data = R"(
!gyro
base:
  name: MyGyro
  P_WS: pose
  t_WS:
bias:
scaling:
cross_sensitivity:
)";

  auto yaml = YAML::Load(yaml_data);

  std::unordered_map<std::string, std::shared_ptr<ExprBase>> exprs;
  std::unordered_map<std::string, std::shared_ptr<TrajBase>> trajs;
  Sensor::FactoryArg args{
    .exprs = exprs,
    .trajs = trajs,
  };

  trajs["pose"] = ConstantTraj<SE3d>::CreateFromExpr(ConstantExpr<SE3d>::Create(smooth::SE3d::Identity()));

  auto sensor = Sensor::Create(yaml, args);
  ASSERT_NE(sensor.get(), nullptr);
  ASSERT_EQ(sensor->name_, "MyGyro");
  ASSERT_EQ(sensor->P_WS_.get(), trajs["pose"].get());
  ASSERT_EQ(sensor->t_WS_->name(), "global_identity_t");

  auto gyro = std::dynamic_pointer_cast<Gyro>(sensor);
  ASSERT_NE(gyro.get(), nullptr);
  ASSERT_EQ(gyro->bias_->name(), "global_identity_t");
  ASSERT_EQ(gyro->scaling_->name(), "global_identity_t");
  ASSERT_EQ(gyro->cross_sensitivity_->name(), "global_identity_t");
}

}  // namespace
