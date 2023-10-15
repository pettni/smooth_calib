// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <fstream>
#include <typeindex>

#include <fmt/ostream.h>
#include <gtest/gtest.h>
#include <smooth/bundle.hpp>
#include <smooth/calib/algebra/exprs/constant.hpp>
#include <smooth/calib/algebra/exprs/var.hpp>
#include <smooth/calib/algebra/trajs/constant.hpp>
#include <smooth/calib/algebra/trajs/spline_impl.hpp>
#include <smooth/calib/algebra/traversal.hpp>
#include <smooth/calib/residuals/acceleration.hpp>
#include <smooth/calib/residuals/dynamics.hpp>
#include <smooth/calib/residuals/landmark_pixel.hpp>
#include <smooth/calib/residuals/magnetic_field.hpp>
#include <smooth/calib/residuals/ndt_residual.hpp>
#include <smooth/calib/residuals/prior_residual.hpp>
#include <smooth/calib/residuals/rate.hpp>
#include <smooth/calib/sensors/autodiff_dynamics.hpp>
#include <smooth/diff.hpp>
#include <smooth/manifolds.hpp>

#include "smooth/calib/losses/huber.hpp"

using namespace smooth;
using namespace smooth::calib;

namespace {

using TestValueType = std::tuple<std::shared_ptr<const Residual>, std::string>;

class ExprTest : public testing::TestWithParam<TestValueType>
{
protected:
  using VarVariant = std::variant<double, VecXd, Vec2d, Vec3d, Vec4d, Vec5d, Vec6d, smooth::SO3d, smooth::SE3d>;

public:
  void SetUp() override
  {
    std::srand(10);
    res  = std::get<0>(GetParam());
    expr = res.get();
    for (const auto * var : collect_variables(std::views::single(expr))) { var_ptrs.push_back(var); }
  }

protected:
  // residual that is being tested
  std::shared_ptr<const Residual> res;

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
        ret.push_back(0.01 * smooth::Random<double>());  // time
      } else if (val_any.type() == std::type_index(typeid(VecXd))) {
        ret.push_back(VecXd{VecXd::Random(ptr->dof())});
      } else if (val_any.type() == std::type_index(typeid(Vec2d))) {
        ret.push_back(Vec2d{Vec2d::Random()});
      } else if (val_any.type() == std::type_index(typeid(Vec3d))) {
        ret.push_back(Vec3d{Vec3d::Random()});
      } else if (val_any.type() == std::type_index(typeid(Vec4d))) {
        ret.push_back(Vec4d{Vec4d::Random()});
      } else if (val_any.type() == std::type_index(typeid(Vec5d))) {
        ret.push_back(Vec5d{Vec5d::Random()});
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
      ys.insert({expr_ptr, std::visit([](const auto & x) -> AnyManifold { return x; }, values[i])});
    }
    return ys;
  }

  // get evaluator
  std::function<VecXd(const std::vector<VarVariant>)> get_evaluator()
  {
    return [this](const std::vector<VarVariant> & values) -> VecXd {
      ValueMap ys       = get_value_map(values);
      const auto result = evaluate(*expr, ys);
      return result.get<VecXd>();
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
  const auto val1    = evaluate(*expr, ys).get<VecXd>();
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
        ASSERT_LE(dx_dy_n.mat().cwiseAbs().maxCoeff(), 1e-3);
      }
    }
  }
}

TEST_P(ExprTest, LossEvaluator)
{
  // generate values
  const auto ys_vals = get_random_values();

  // compute derivative of loss value and pack into ExprDerivative
  auto f_diff = [this](const std::vector<VarVariant> & values) -> double {
    ValueMap ys       = get_value_map(values);
    const auto result = evaluate(*res, ys);
    return res->loss(result);
  };
  const auto [u_, dr_dys_n_mat] = diff::dr<1, diff::Type::Numerical>(f_diff, wrt(ys_vals));
  Der dr_dys_n{expr->dof()};
  for (Eigen::Index dof_start = 0; const auto * ptr : var_ptrs) {
    const auto dof_i  = ptr->dof();
    dr_dys_n.wrt(ptr) = dr_dys_n_mat.middleCols(dof_start, dof_i);
    dof_start += dof_i;
  }

  // compute compensated \tilde r and \tilde J
  auto ys                     = get_value_map(ys_vals);
  auto [rtilde, dr_das_tilde] = evaluate_der(*res, ys);
  res->loss_update(rtilde, dr_das_tilde);

  // expect derivative of 0.5 rho(r'r)  to be rtilde' Jtilde
  for (const auto * aptr : var_ptrs) {
    const auto J_num = dr_dys_n.at(aptr).mat();
    if (dr_das_tilde.contains(aptr)) {
      const auto Jtilde = dr_das_tilde.at(aptr).mat();
      ASSERT_TRUE((rtilde.transpose() * Jtilde).isApprox(J_num, 1e-4));
    } else {
      ASSERT_LE(J_num.cwiseAbs().maxCoeff(), 1e-3);
    }
  }
}

TEST_P(ExprTest, Graph)
{
  const auto graph = render_graph(std::ranges::single_view{expr});
  ASSERT_GE(graph.size(), 0);

  // std::filesystem::path path{std::get<1>(GetParam()) + ".dot"};
  // std::ofstream file(path);
  // file << graph;
  // file.close();
}

////////////////////////////
//     TEST VALUES        //
////////////////////////////

const auto get_test_values = []() -> std::vector<TestValueType> {
  std::vector<TestValueType> test_values;

  // VARIABLES

  auto t_WS_var = Var<double>::Create();
  t_WS_var->set_name("t_WS");
  auto bias_var              = Var<Vec3d>::Create();
  auto scaling_var           = Var<Vec3d>::Create();
  auto cross_sensitivity_var = Var<Vec6d>::Create();
  auto lm_W                  = Var<Vec3d>::Create();
  lm_W->set_name("lm_W");

  // TRAJECTORIES

  auto t_traj = ConstantTraj<double>::CreateFromExpr(t_WS_var);
  t_traj->set_name("t_traj");
  auto x_traj = SplineTraj<SE3d, 3>::CreateFromInterval(0., 1., 0.2);
  x_traj->set_name("x_traj");
  for (auto i = 0u; const auto & knot : x_traj->knots()) { knot->set_name("x_traj_" + std::to_string(i++)); }

  auto bias_traj    = ConstantTraj<Vec3d>::CreateFromExpr(bias_var);
  auto scaling_traj = ConstantTraj<Vec3d>::CreateFromExpr(scaling_var);
  auto cs_traj      = ConstantTraj<Vec6d>::CreateFromExpr(cross_sensitivity_var);

  // SENSORS

  auto lidar = std::make_shared<Lidar>("lidar", t_traj, x_traj);

  auto accelerometer                = std::make_shared<Accelerometer>("accelerometer", t_traj, x_traj);
  accelerometer->bias_              = bias_traj;
  accelerometer->scaling_           = scaling_traj;
  accelerometer->cross_sensitivity_ = cs_traj;

  auto gyro                = std::make_shared<Gyro>("gyro", t_traj, x_traj);
  gyro->bias_              = bias_traj;
  gyro->scaling_           = scaling_traj;
  gyro->cross_sensitivity_ = cs_traj;

  auto magnetometer          = std::make_shared<Magnetometer>("magnetormeter", t_traj, x_traj);
  magnetometer->inclination_ = Var<double>::Create();

  auto camera            = std::make_shared<Camera>("camera", t_traj, x_traj);
  camera->camera_matrix_ = ConstantExpr<Vec4d>::Create({1, 1, 0, 0});
  camera->distortion_    = ConstantExpr<Vec5d>::Create({0., 0., 0., 0., 0.});

  const auto f = []<typename T>(const T, const SE3<T> & x, const Eigen::Vector<T, 6> & v, const Eigen::VectorX<T> & phi)
    -> Eigen::Vector<T, 6> { return x.log() + v.cwiseProduct(phi); };
  auto dyn = std::make_shared<smooth::calib::AutodiffDynamics<decltype(f)>>("ad_dyn", 6, f);
  dyn->phi_->set_name("phi");
  dyn->P_WS_ = x_traj;

  // RESIDUALS

  // prior residual
  std::shared_ptr<const Var<Vec2d>> var = Var<Vec2d>::Create(Vec2d::Random(), VecXd{{1, 0.5}});
  test_values.push_back({std::make_shared<PriorResidual<Vec2d>>(var), "prior"});

  // rate
  auto rate_residual = std::make_shared<RateResidual>(gyro, 0.5, Vec3d{1, 2, 3});
  test_values.push_back({rate_residual, "rate"});

  // magnetic field
  auto mag_residual = std::make_shared<MagneticFieldResidual>(magnetometer, 0.5, Vec3d{1., 2., 3.});
  test_values.push_back({mag_residual, "magnetic_field"});

  // acceleration
  auto acc_residual = std::make_shared<AccelerationResidual>(accelerometer, 0.5, Vec3d{1., 2., 3.});
  test_values.push_back({acc_residual, "acceleration"});

  // acc with loss
  auto acc_residual_loss = std::make_shared<AccelerationResidual>(accelerometer, 0.5, Vec3d{1., 2., 3.});
  acc_residual_loss->set_loss_function(std::make_shared<HuberLoss>(), false);
  test_values.push_back({acc_residual_loss, "acceleration_loss"});

  // acc with cwise loss
  auto acc_residual_loss_cwise = std::make_shared<AccelerationResidual>(accelerometer, 0.5, Vec3d{1., 2., 3.});
  acc_residual_loss_cwise->set_loss_function(std::make_shared<HuberLoss>(), true);
  test_values.push_back({acc_residual_loss_cwise, "acceleration_loss_cwise"});

  // pixel landmark
  auto px_residual = std::make_shared<LandmarkPixelResidual>(camera, lm_W, 0.5, Vec2d{100, 200});
  test_values.push_back({px_residual, "landmark"});

  // ndt residual
  std::vector<NdtResidual::StampedPoint> pcl;
  for (double t = 0.1; t < .99; t += 0.05) {
    pcl.push_back(NdtResidual::StampedPoint{.t_S = t, .p_S = Vec3d::Random()});
  }
  auto ndt_residual = std::make_shared<NdtResidual>(lidar, pcl);
  test_values.push_back({ndt_residual, "ndt"});

  // ndt with loss
  auto ndt_residual_loss = std::make_shared<NdtResidual>(lidar, pcl);
  ndt_residual_loss->set_loss_function(std::make_shared<HuberLoss>(), true);
  test_values.push_back({ndt_residual_loss, "ndt_loss"});

  // dynamics
  auto dynres = std::make_shared<DynamicsResidual>(dyn, 0.5);
  test_values.push_back({dynres, "dynres"});

  return test_values;
};

const auto test_names = [](const testing::TestParamInfo<ExprTest::ParamType> & info) {
  return std::get<1>(info.param);
};

INSTANTIATE_TEST_SUITE_P(ExprTestSuite, ExprTest, testing::ValuesIn(get_test_values()), test_names);

}  // namespace
