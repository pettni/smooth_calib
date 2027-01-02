// Copyright (C) 2023 Petter Nilsson. MIT License.

#include <ezconfig/yaml.hpp>
#include <ezconfig/yaml_types/stl.hpp>
#include <gtest/gtest.h>
#include <smooth/calib/algebra/exprs/expr_base.hpp>
#include <smooth/lie_groups.hpp>
#include <smooth/se2.hpp>
#include <yaml-cpp/yaml.h>

#include "smooth/calib/algebra/exprs/constant.hpp"
#include "smooth/calib/algebra/exprs/var.hpp"
#include "smooth/calib/algebra/trajs/constant.hpp"
#include "smooth/calib/algebra/trajs/product.hpp"
#include "smooth/calib/algebra/trajs/traj.hpp"
#include "smooth/calib/algebra/traversal.hpp"
#include "smooth/calib/config.hpp"
#include "smooth/calib/data/rosbag_source.hpp"
#include "smooth/calib/data/transforms/subsample.hpp"
#include "smooth/calib/residuals/prior_residual.hpp"
#include "smooth/calib/types.hpp"

using namespace smooth;
using namespace smooth::calib;

TEST(Config, RegisteredDataTypes)
{
  const auto source = YAML::Load("!rosbag {filename: test.db3, datasets: [], t_beg: null, t_len: null}")
                        .as<std::shared_ptr<DataSource>>();
  EXPECT_NE(dynamic_cast<RosbagSource *>(source.get()), nullptr);

  const auto transform = YAML::Load("!subsample {type: DK, dt: null, k: 2}").as<std::unique_ptr<Transform>>();
  EXPECT_NE(dynamic_cast<Subsample *>(transform.get()), nullptr);
}

TEST(Config, VarScalar)
{
  std::string yaml_str{
    R"(
!var_scalar
prior_val: 1.5
prior_std: [2.5]
)"};

  std::unordered_map<std::string, std::shared_ptr<ExprBase>> exprs;
  auto expr_ptr = ExprBase::Create(YAML::Load(yaml_str), ExprBase::FactoryArg{.exprs = exprs});
  auto var_ptr  = std::dynamic_pointer_cast<Var<double>>(expr_ptr);

  ASSERT_NE(var_ptr, nullptr);
  ASSERT_DOUBLE_EQ(var_ptr->prior_val(), 1.5);
  ASSERT_TRUE(var_ptr->prior_std().isApprox(Eigen::VectorXd{{2.5}}));
}

TEST(Config, VarSE2)
{
  std::string yaml_str{
    R"(
!var_se2
prior_val:
  translation: [1, 2]
  orientation: 1.41
prior_std: [2.5, 3.5, 4.5]
)"};

  std::unordered_map<std::string, std::shared_ptr<ExprBase>> exprs;
  auto expr_ptr = ExprBase::Create(YAML::Load(yaml_str), ExprBase::FactoryArg{.exprs = exprs});
  auto var_ptr  = std::dynamic_pointer_cast<Var<SE2d>>(expr_ptr);

  ASSERT_NE(var_ptr, nullptr);
  ASSERT_TRUE(var_ptr->prior_val().isApprox(SE2d{SO2d{1.41}, Vec2d{1, 2}}));
  ASSERT_TRUE(var_ptr->prior_std().isApprox(Eigen::VectorXd{{2.5, 3.5, 4.5}}));
}

TEST(Config, CExprVec4)
{
  std::string yaml_str{
    R"(
!const_expr_vec4
[5.,4.,3.,2.]
)"};

  std::unordered_map<std::string, std::shared_ptr<ExprBase>> exprs;
  auto expr_ptr  = ExprBase::Create(YAML::Load(yaml_str), ExprBase::FactoryArg{.exprs = exprs});
  auto cexpr_ptr = std::dynamic_pointer_cast<ConstantExpr<Vec4d>>(expr_ptr);

  ASSERT_NE(cexpr_ptr, nullptr);
  ASSERT_TRUE(cexpr_ptr->x_.isApprox(Vec4d{5, 4, 3, 2}));
}

class ExprConfigTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    std::string expr_config{
      R"(
expr1:
  !var_vec3
  prior_val: [5., 4., 3.]
  prior_std: [1., 1., 1.]
expr2:
  !const_expr_vec3
  [5.,4.,3.]
)"};

    std::string traj_config{
      R"(
traj1:
  !const_traj_vec3
  name: first_traj
  expr: expr1
traj2:
  !const_traj_vec3
  name: second_traj
  expr: expr2
)"};

    for (const auto & item : YAML::Load(expr_config)) {
      expr_map[item.first.as<std::string>()] = ExprBase::Create(item.second, {expr_map});
    }

    for (const auto & item : YAML::Load(traj_config)) {
      traj_map[item.first.as<std::string>()] = TrajBase::Create(item.second, {expr_map, traj_map});
    }
  }

  std::unordered_map<std::string, std::shared_ptr<smooth::calib::ExprBase>> expr_map;
  std::unordered_map<std::string, std::shared_ptr<smooth::calib::TrajBase>> traj_map;
};

TEST_F(ExprConfigTest, ConstTrajVec3)
{
  const std::string cfg{
    R"(
!const_traj_vec3
name: my_traj_1
expr: expr1
)"};

  auto traj_ptr = TrajBase::Create(YAML::Load(cfg), {expr_map, traj_map});
  ASSERT_EQ(traj_ptr->name(), "my_traj_1");

  auto ctraj_ptr = std::dynamic_pointer_cast<ConstantTraj<Vec3d>>(traj_ptr);
  ASSERT_NE(ctraj_ptr, nullptr);
}

TEST_F(ExprConfigTest, ProdTrajVec3)
{
  std::string cfg{
    R"(
!prod_traj_vec3
name: my_traj_2
lhs: traj1
rhs: traj2
)"};

  const auto traj_ptr = TrajBase::Create(YAML::Load(cfg), {expr_map, traj_map});
  ASSERT_EQ(traj_ptr->name(), "my_traj_2");

  auto typed_traj_ptr = std::dynamic_pointer_cast<ProductTraj<Vec3d>>(traj_ptr);
  ASSERT_NE(typed_traj_ptr, nullptr);
  ASSERT_EQ(static_cast<const TrajBase *>(typed_traj_ptr->lhs_.get()), traj_map.at("traj1").get());
  ASSERT_EQ(static_cast<const TrajBase *>(typed_traj_ptr->rhs_.get()), traj_map.at("traj2").get());
}

TEST_F(ExprConfigTest, ExplicitPriorVec3)
{
  const auto residuals = Residual::Create(YAML::Load(R"(
!prior_vec3
expr: expr1
prior: [1, 2, 1]
std: [2, 4, 8]
)"), {.exprs = expr_map, .sensors = {}, .data = {}});
  ASSERT_EQ(residuals.size(), 1u);

  const auto var = std::dynamic_pointer_cast<Var<Vec3d>>(expr_map.at("expr1"));
  const PriorResidual<Vec3d> direct(var, Vec3d{1., 2., 1.}, Vec3d{0.5, 0.25, 0.125}.asDiagonal());
  const auto [value, jacobian] = evaluate_der(*residuals.front());
  const auto [expected, expected_jacobian] = evaluate_der(direct);
  EXPECT_TRUE(value.isApprox(expected));
  EXPECT_TRUE(jacobian.at(var.get()).mat().isApprox(expected_jacobian.at(var.get()).mat()));
}

TEST_F(ExprConfigTest, NonpositiveExplicitPriorStd)
{
  auto cfg = YAML::Load("!prior_vec3 {expr: expr1, prior: [1, 2, 1], std: [2, 4, 8]}");
  for (double sigma : {0., -1.}) {
    cfg["std"][1] = sigma;
    EXPECT_THROW(Residual::Create(cfg, {.exprs = expr_map, .sensors = {}, .data = {}}), std::runtime_error);
  }
}

TEST_F(ExprConfigTest, InferredPriorVec3WithFixedCoordinates)
{
  const auto var = Var<Vec3d>::Create(Vec3d{1., 2., 3.}, Vec3d{0., 2., -1.});
  expr_map["fixed_var"] = var;
  const auto residuals = Residual::Create(YAML::Load(R"(
!prior_vec3
expr: fixed_var
prior:
std:
)"), {.exprs = expr_map, .sensors = {}, .data = {}});
  ASSERT_EQ(residuals.size(), 1u);

  ValueMap values;
  values.emplace(var.get(), Vec3d{2., 4., 6.});
  const auto [value, jacobian] = evaluate_der(*residuals.front(), values);
  const Eigen::Matrix3d expected_jacobian = Vec3d{0., 0.5, 0.}.asDiagonal();
  EXPECT_TRUE(value.isApprox(Vec3d{0., 1., 0.}));
  EXPECT_TRUE(jacobian.at(var.get()).mat().isApprox(expected_jacobian));
}

TEST(Config, FullRead)
{
  std::string cfg{
    R"(
expr:
  my_var1:
    !var_vec2
    prior_val: [1, 2]
    prior_std: [1, 1]
  my_var2:
    !var_se3
    prior_val:
      translation: [1, 2, 3]
      orientation:
        qx: 0.
        qy: 0.
        qz: 0.
        qw: 1.
    prior_std: [1, 1, 1, 1, 1, 1]
traj:
  - !const_traj_se3
    name: sensor_traj
    expr: my_var2
sensors:
  - !lidar
    base:
      name: lidar
      P_WS: sensor_traj
      t_WS: null
data:
  sources: []
  transforms:
residuals:
  - !prior_vec2
    expr: my_var1
    prior:
    std:
)"};

  const auto problem = read_problem(YAML::Load(cfg));

  ASSERT_EQ(problem.exprs.size(), 2);
  ASSERT_EQ(problem.trajs.size(), 1);
  ASSERT_EQ(problem.sensors.size(), 1);
  ASSERT_EQ(problem.datasets.size(), 0);
  ASSERT_EQ(problem.residuals.size(), 1);
}
