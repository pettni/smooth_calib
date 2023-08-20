// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <typeindex>

#include <fmt/ostream.h>
#include <gtest/gtest.h>
#include <smooth/bundle.hpp>
#include <smooth/calib/expr/trajs/constant.hpp>
#include <smooth/calib/expr/trajs/spline.hpp>
#include <smooth/calib/expr/traversal.hpp>
#include <smooth/calib/expr/var.hpp>
#include <smooth/calib/residuals/ndt_residual.hpp>
#include <smooth/calib/residuals/prior_residual.hpp>
#include <smooth/calib/residuals/rate.hpp>
#include <smooth/diff.hpp>
#include <smooth/manifolds.hpp>

using namespace smooth;
using namespace smooth::calib;

namespace {

using TestValueType = std::tuple<std::shared_ptr<const ExprBase>, std::string>;

class ExprTest : public testing::TestWithParam<TestValueType>
{
  using VarVariant = std::variant<double, VecXd, Vec2d, Vec3d, Vec6d, smooth::SO3d, smooth::SE3d>;

public:
  void SetUp() override
  {
    std::srand(10);
    expr = std::get<0>(GetParam()).get();
    for (const auto * var : collect_variables(std::views::single(expr))) { var_ptrs.push_back(var); }
  }

protected:
  // expression that is being tested
  const ExprBase * expr;

  // all variables
  std::vector<const VarBase *> var_ptrs;

  // get random variable values
  std::vector<VarVariant> get_random_values()
  {
    std::vector<VarVariant> ret{};
    for (const auto * ptr : var_ptrs) {
      const auto val_any = ptr->prior_val_any();
      if (val_any.type() == std::type_index(typeid(double))) {
        ret.push_back(0.01 * smooth::Random<double>());
      } else if (val_any.type() == std::type_index(typeid(VecXd))) {
        ret.push_back(VecXd{VecXd::Random()});
      } else if (val_any.type() == std::type_index(typeid(Vec2d))) {
        ret.push_back(Vec2d{Vec2d::Random()});
      } else if (val_any.type() == std::type_index(typeid(Vec3d))) {
        ret.push_back(Vec3d{Vec3d::Random()});
      } else if (val_any.type() == std::type_index(typeid(Vec6d))) {
        ret.push_back(Vec6d{Vec6d::Random()});
      } else if (val_any.type() == std::type_index(typeid(smooth::SO3d))) {
        ret.push_back(smooth::SO3d::Random());
      } else if (val_any.type() == std::type_index(typeid(smooth::SE3d))) {
        ret.push_back(smooth::SE3d::Random());
      } else {
        throw std::runtime_error(fmt::format("Unhandled type: '{}'", val_any.type().name()));
      }
    }
    return ret;
  }

  // get variable map filled with values
  ValueMap get_value_map(const std::vector<VarVariant> & values)
  {
    ValueMap ys;
    for (auto i = 0u; i < values.size(); ++i) {
      const auto * expr_ptr = dynamic_cast<const ExprBase *>(var_ptrs[i]);
      ys[expr_ptr]          = std::visit([](const auto & x) -> std::any { return x; }, values[i]);
    }
    return ys;
  }

  // get evaluator
  std::function<VecXd(const std::vector<VarVariant>)> get_evaluator()
  {
    return [this](const std::vector<VarVariant> & values) -> VecXd {
      ValueMap ys       = get_value_map(values);
      const auto result = evaluate(*expr, ys);
      return std::any_cast<VecXd>(result);
    };
  }
};

////////////////////////////
//        TESTS           //
////////////////////////////

TEST_P(ExprTest, Evaluator)
{
  const auto ys_vals = get_random_values();
  auto ys            = get_value_map(ys_vals);
  const auto val1    = std::any_cast<VecXd>(evaluate(*expr, ys));
  const auto val2    = get_evaluator()(ys_vals);

  ASSERT_TRUE(val1.isApprox(val2));
}

TEST_P(ExprTest, VerifyDerivative)
{
  for (auto i = 0u; i < 5; ++i) {
    const auto ys_vals   = get_random_values();
    auto ys              = get_value_map(ys_vals);
    const auto evaluator = get_evaluator();

    // analytical derivative
    const auto [val_a, dx_dys_a] = evaluate_der(*expr, ys);

    // numerical derivative
    const auto [_, dx_dys_n_mat] = smooth::diff::dr<1, diff::Type::Numerical>(evaluator, wrt(ys_vals));
    Der dx_dys_n{expr->dof()};
    for (Eigen::Index dof_start = 0; const auto * ptr : var_ptrs) {
      const auto dof_i  = ptr->dof();
      dx_dys_n.wrt(ptr) = dx_dys_n_mat.middleCols(dof_start, dof_i);
      dof_start += dof_i;
    }

    // compare
    for (const auto * ptr : var_ptrs) {
      const auto & dx_dy_n = dx_dys_n.at(ptr);
      if (dx_dys_a.contains(ptr)) {
        // expect equal
        const auto & dx_dy_a = dx_dys_a.at(ptr);
        ASSERT_TRUE(dx_dy_n.mat().isApprox(dx_dy_a.mat(), 1e-4));
      } else {
        // if not present expect zero
        ASSERT_LE(dx_dy_n.mat().cwiseAbs().maxCoeff(), 1e-5);
      }
    }
  }
}

////////////////////////////
//     TEST VALUES        //
////////////////////////////

const auto get_test_values = []() -> std::vector<TestValueType> {
  std::vector<TestValueType> test_values;

  // VARIABLES

  auto t_WS_var              = Var<double>::Create();
  auto bias_var              = Var<Vec3d>::Create();
  auto scaling_var           = Var<Vec3d>::Create();
  auto cross_sensitivity_var = Var<Vec6d>::Create();

  // TRAJECTORIES

  auto t_traj = ConstantTraj<double>::CreateFromExpr(t_WS_var);
  auto x_traj = SplineTraj<SE3d, 3>::CreateFromInterval(0., 1., 0.2);

  // SENSORS

  auto lidar = std::make_shared<Lidar>("lidar", t_traj, x_traj);

  std::shared_ptr<Gyro> gyro = std::make_shared<Gyro>("gyro", t_traj, x_traj);
  gyro->bias_                = ConstantTraj<Vec3d>::CreateFromExpr(bias_var);
  gyro->scaling_             = ConstantTraj<Vec3d>::CreateFromExpr(scaling_var);
  gyro->cross_sensitivity_   = ConstantTraj<Vec6d>::CreateFromExpr(cross_sensitivity_var);

  // prior residual
  std::shared_ptr<const Var<Vec2d>> var = Var<Vec2d>::Create(Vec2d::Random(), VecXd{{1, 0.5}});
  test_values.push_back({std::make_shared<PriorResidual<Vec2d>>(var), "prior"});

  // rate
  auto rate_residual = std::make_shared<RateResidual>(gyro, 0.5, Vec3d{1, 2, 3});
  test_values.push_back({rate_residual, "rate"});

  // ndt residual
  std::vector<NdtResidual::StampedPoint> pcl;
  for (double t = 0.1; t < .99; t += 0.05) {
    pcl.push_back(NdtResidual::StampedPoint{.t_S = t, .p_S = Vec3d::Random()});
  }
  auto ndt_residual = std::make_shared<NdtResidual>(lidar, pcl);
  test_values.push_back({ndt_residual, "ndt"});

  return test_values;
};

const auto test_names = [](const testing::TestParamInfo<ExprTest::ParamType> & info) {
  return std::get<1>(info.param);
};

INSTANTIATE_TEST_SUITE_P(ExprTestSuite, ExprTest, testing::ValuesIn(get_test_values()), test_names);

}  // namespace
