// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <random>

#include <gtest/gtest.h>
#include <smooth/calib/algebra/exprs/constant.hpp>
#include <smooth/calib/algebra/exprs/product.hpp>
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

TEST(Problem, AccelerometerInUniformTurn)
{
  // Forward speed 2 m/s and yaw rate 0.5 rad/s give 1 m/s² of lateral acceleration.
  const Vec6d twist{2., 0., 0., 0., 0., 0.5};
  std::vector<std::shared_ptr<const Expr<SE3d>>> knots;
  for (int i = 0; i < 4; ++i) { knots.push_back(Var<SE3d>::Create(SE3d::exp(i * twist))); }
  const auto trajectory = SplineTraj<SE3d, 3>::CreateFromExpr(0., 1., knots);
  const auto sensor = std::make_shared<Accelerometer>("imu", ConstantTraj<double>::CreateFromVal(0.), trajectory);
  sensor->bias_              = ConstantTraj<Vec3d>::CreateFromVal(Vec3d::Zero());
  sensor->scaling_           = ConstantTraj<Vec3d>::CreateFromVal(Vec3d::Zero());
  sensor->cross_sensitivity_ = ConstantTraj<Vec6d>::CreateFromVal(Vec6d::Zero());

  Problem problem(std::vector<std::shared_ptr<Residual>>{
    std::make_shared<AccelerationResidual>(sensor, 0.5, Vec3d{0., 1., 9.81}),
  });
  const auto x = problem.x0();
  EXPECT_TRUE(problem(x).isZero(1e-10));
  const Eigen::MatrixXd J = problem.jacobian(x);
  const auto [value, J_num] = smooth::diff::dr<1, smooth::diff::Type::Numerical>(problem, smooth::wrt(x));
  EXPECT_TRUE(J.isApprox(J_num, 1e-6));
}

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

static void check_linearization(Problem & problem, const Problem::VarVector & x)
{
  const auto [r, J] = problem.value_and_jacobian(x);
  const Eigen::MatrixXd H = J.transpose() * J;
  const Eigen::VectorXd g = J.transpose() * r;
  BlockAccumulator out(J.cols());
  problem.linearize(out, x);
  EXPECT_EQ(out.rows(), r.size());
  EXPECT_NEAR(out.norm(), r.stableNorm(), 1e-12);
  EXPECT_TRUE(Eigen::MatrixXd(out.hessian()).isApprox(H));
  EXPECT_TRUE(out.gradient().isApprox(g));
}

TEST(Problem, ClockOffsetChangesSplineSupport)
{
  const auto clock_offset = Var<double>::Create(0.);
  const std::vector<std::shared_ptr<const Expr<double>>> knots{
    Var<double>::Create(1.), Var<double>::Create(4.), Var<double>::Create(9.),
    Var<double>::Create(16.), Var<double>::Create(25.),
  };
  const auto make_problem = [&] {
    const auto spline = SplineTraj<double, 3>::CreateFromExpr(0., 1., knots);
    const auto time   = ProductExpr<double>::Create(ConstantExpr<double>::Create(0.75), clock_offset);
    return Problem(std::vector<std::shared_ptr<Residual>>{
      std::make_shared<PriorResidual<double>>(spline->x(time), 0., Eigen::MatrixXd::Identity(1, 1)),
    });
  };
  auto problem = make_problem();
  const auto x0 = problem.x0();
  const auto column_for = [&](double prior) {
    const auto it = std::ranges::find_if(x0, [=](const auto & x) { return x.m().template get<double>() == prior; });
    return static_cast<Eigen::Index>(it - x0.begin());
  };
  const auto offset_col = column_for(0.);
  const auto first_col  = column_for(1.);
  const auto last_col   = column_for(25.);
  ASSERT_EQ(smooth::dof(x0), 6);
  ASSERT_LT(offset_col, 6);
  ASSERT_LT(first_col, 6);
  ASSERT_LT(last_col, 6);

  for (const double offset : {0., 0.5, 0.}) {
    SCOPED_TRACE(offset);
    Eigen::VectorXd delta = Eigen::VectorXd::Zero(6);
    delta(offset_col)     = offset;
    const auto x         = smooth::rplus(x0, delta);
    auto rebuilt         = make_problem();
    check_linearization(problem, x);

    const auto [residual, jacobian] = problem.value_and_jacobian(x);
    const Eigen::MatrixXd J         = jacobian;
    EXPECT_TRUE(residual.isApprox(rebuilt(x)));
    EXPECT_TRUE(problem(x).isApprox(residual));
    EXPECT_TRUE(Eigen::MatrixXd(jacobian).isApprox(J));
    EXPECT_TRUE(J.isApprox(Eigen::MatrixXd(rebuilt.jacobian(x))));
    const auto [value, J_num] = smooth::diff::dr<1, smooth::diff::Type::Numerical>(problem, smooth::wrt(x));
    EXPECT_TRUE(J.isApprox(J_num, 1e-6));

    if (offset == 0.) {
      EXPECT_GT(J(0, first_col), 0.);
      EXPECT_EQ(J(0, last_col), 0.);
    } else {
      EXPECT_EQ(J(0, first_col), 0.);
      EXPECT_GT(J(0, last_col), 0.);
    }
  }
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
  check_linearization(prob, x);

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
