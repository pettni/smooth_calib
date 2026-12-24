// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <random>

#include <gtest/gtest.h>
#include <smooth/calib/algebra/exprs/constant.hpp>
#include <smooth/calib/algebra/trajs/constant.hpp>
#include <smooth/calib/algebra/trajs/spline_impl.hpp>
#include <smooth/calib/problem.hpp>
#include <smooth/calib/residuals/acceleration.hpp>
#include <smooth/calib/residuals/landmark_pixel.hpp>
#include <smooth/calib/residuals/prior_residual.hpp>
#include <smooth/calib/residuals/rate.hpp>
#include <smooth/diff.hpp>

using namespace smooth;
using namespace smooth::calib;

TEST(Problem, Derivative)
{
  auto t_WS_var              = Var<double>::Create();
  auto bias_var              = Var<Vec3d>::Create();
  auto scaling_var           = Var<Vec3d>::Create();
  auto cross_sensitivity_var = Var<Vec6d>::Create();

  auto t_traj       = ConstantTraj<double>::CreateFromExpr(t_WS_var);
  auto x_traj       = SplineTraj<smooth::SE3d, 3>::CreateFromInterval(0., 1., 0.2);
  auto bias_traj    = ConstantTraj<Vec3d>::CreateFromExpr(bias_var);
  auto scaling_traj = ConstantTraj<Vec3d>::CreateFromExpr(scaling_var);
  auto cs_traj      = ConstantTraj<Vec6d>::CreateFromExpr(cross_sensitivity_var);

  auto accelerometer                = std::make_shared<Accelerometer>("accelerometer", t_traj, x_traj);
  accelerometer->bias_              = bias_traj;
  accelerometer->scaling_           = scaling_traj;
  accelerometer->cross_sensitivity_ = cs_traj;
  auto gyro                         = std::make_shared<Gyro>("gyro", t_traj, x_traj);
  gyro->bias_                       = bias_traj;
  gyro->scaling_                    = scaling_traj;
  gyro->cross_sensitivity_          = cs_traj;
  auto camera                       = std::make_shared<Camera>("camera", t_traj, x_traj);
  camera->camera_matrix_            = ConstantExpr<Vec4d>::Create({500, 500, 320, 240});
  camera->distortion_               = ConstantExpr<Vec5d>::Create({0., 0., 0., 0., 0.});

  auto lm_W = Var<Vec3d>::Create();

  smooth::SE3d P_BS1(smooth::SO3d::Identity(), Eigen::Vector3d{1, 0, 0.5});
  smooth::SE3d P_BS2(smooth::SO3d::rot_x(0.5), Eigen::Vector3d{0, 0.2, 0});
  smooth::SE3d P_BS3(smooth::SO3d::rot_y(-0.5), Eigen::Vector3d{0.2, 0, 0});

  auto acc_residual  = std::make_shared<AccelerationResidual>(accelerometer, 0.5, Vec3d{1., 2., 3.});
  auto rate_residual = std::make_shared<RateResidual>(gyro, 0.5, Vec3d{1, 2, 3});
  auto px_residual   = std::make_shared<LandmarkPixelResidual>(camera, lm_W, 0.5, Vec2d{100, 200});

  std::vector<std::shared_ptr<Residual>> residuals{
    acc_residual,
    rate_residual,
    px_residual,
  };

  Problem prob(residuals);

  // get and randomize prior
  auto xs = prob.x0();
  xs      = ::smooth::rplus(xs, 0.2 * Eigen::VectorXd::Random(::smooth::dof(xs)));

  const auto J_ana      = prob.jacobian(xs);
  const auto [U, J_num] = smooth::diff::dr<1, smooth::diff::Type::Numerical>(prob, smooth::wrt(xs));

  ASSERT_TRUE(Eigen::MatrixXd(J_ana).isApprox(J_num, 1e-6));
}

TEST(Problem, FixedCoordinates)
{
  const Vec3d initial{1., 2., 3.};
  const auto free    = Var<Vec3d>::Create(initial);
  const auto partial = Var<Vec3d>::Create(initial, Vec3d{-1., 1., -1.});
  const auto fixed   = Var<Vec3d>::CreateFixed(initial);
  const Eigen::Matrix3d sqrt_info = Eigen::Matrix3d::Identity();

  const std::vector<std::shared_ptr<Residual>> residuals{
    std::make_shared<PriorResidual<Vec3d>>(free, Vec3d::Zero(), sqrt_info),
    std::make_shared<PriorResidual<Vec3d>>(partial, Vec3d::Zero(), sqrt_info),
    std::make_shared<PriorResidual<Vec3d>>(fixed, Vec3d::Zero(), sqrt_info),
  };
  Problem prob(residuals);
  auto x = prob.x0();

  ASSERT_EQ(smooth::dof(x), 4);
  x = smooth::rplus(x, Vec4d::Ones());

  Eigen::VectorXd expected(9);
  expected << 2., 3., 4., 1., 3., 3., 1., 2., 3.;
  ASSERT_TRUE(prob(x).isApprox(expected));

  const Eigen::MatrixXd J_ana = prob.jacobian(x);
  ASSERT_EQ(J_ana.rows(), expected.size());
  ASSERT_EQ(J_ana.cols(), smooth::dof(x));
  const auto [U, J_num] = smooth::diff::dr<1, smooth::diff::Type::Numerical>(prob, smooth::wrt(x));
  EXPECT_TRUE(J_ana.isApprox(J_num, 1e-6));
}

TEST(Problem, ResidualLifetime)
{
  auto residual = std::make_shared<PriorResidual<Vec3d>>(Var<Vec3d>::Create());
  std::weak_ptr<const Residual> observer = residual;
  {
    Problem problem(std::vector<std::shared_ptr<Residual>>{std::move(residual)});
    ASSERT_FALSE(observer.expired());
    const auto x = problem.x0();
    EXPECT_TRUE(problem(x).isZero());
    EXPECT_TRUE(Eigen::MatrixXd(problem.jacobian(x)).isIdentity());
  }
  EXPECT_TRUE(observer.expired());
}
