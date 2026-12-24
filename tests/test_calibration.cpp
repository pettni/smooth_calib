// Copyright (C) 2026 Petter Nilsson. MIT License.

#include <cmath>

#include <gtest/gtest.h>
#include <smooth/calib/algebra/exprs/constant.hpp>
#include <smooth/calib/algebra/exprs/var.hpp>
#include <smooth/calib/algebra/trajs/constant.hpp>
#include <smooth/calib/algebra/trajs/product.hpp>
#include <smooth/calib/algebra/trajs/spline_impl.hpp>
#include <smooth/calib/problem.hpp>
#include <smooth/calib/residuals/acceleration.hpp>
#include <smooth/calib/residuals/landmark_pixel.hpp>
#include <smooth/calib/residuals/rate.hpp>
#include <smooth/optim.hpp>
#include <smooth/spline/bspline.hpp>

using namespace smooth;
using namespace smooth::calib;

TEST(Calibration, CameraImu)
{
  constexpr double dt = 0.4;
  std::vector<SE3d> truth;
  std::vector<std::shared_ptr<const Expr<SE3d>>> knots;
  for (int i = 0; i < 9; ++i) {
    const double u = i - 4.;
    truth.push_back(
      SE3d::exp(
        Vec6d{
          0.15 * u,
          0.3 * std::sin(u),
          0.2 * std::cos(u),
          0.15 * std::sin(1.5 * u),
          0.2 * std::cos(u),
          0.1 * std::sin(2. * u)}));
    knots.push_back(Var<SE3d>::Create(truth.back() + Vec6d{0.03, -0.02, 0.01, 0.02, -0.01, 0.01}));
  }
  const BSpline<3, SE3d> reference(0., dt, truth);
  const auto body = SplineTraj<SE3d, 3>::CreateFromExpr(0., dt, knots);

  // The IMU defines the body frame and the reference clock.
  const auto clock = ConstantTraj<double>::CreateFromVal(0.);
  const auto acc   = std::make_shared<Accelerometer>("acc", clock, body);
  const auto gyro  = std::make_shared<Gyro>("gyro", clock, body);
  acc->bias_ = gyro->bias_ = ConstantTraj<Vec3d>::CreateFromVal(Vec3d::Zero());
  acc->scaling_ = gyro->scaling_ = ConstantTraj<Vec3d>::CreateFromVal(Vec3d::Zero());
  acc->cross_sensitivity_ = gyro->cross_sensitivity_ = ConstantTraj<Vec6d>::CreateFromVal(Vec6d::Zero());

  constexpr double offset = 0.025;
  const SE3d P_BC(SO3d::rot_y(0.1), Vec3d{0.1, -0.05, 0.02});
  const auto delay  = Var<double>::Create(0.);
  const auto mount  = Var<SE3d>::Create(SE3d::Identity());
  const auto camera = std::make_shared<Camera>(
    "camera",
    ConstantTraj<double>::CreateFromExpr(delay),
    ProductTraj<SE3d>::Create(body, ConstantTraj<SE3d>::CreateFromExpr(mount)));
  camera->camera_matrix_ = ConstantExpr<Vec4d>::Create({400., 400., 320., 240.});
  camera->distortion_    = ConstantExpr<Vec5d>::Create(Vec5d::Zero());

  const std::vector<Vec3d> landmarks{{-1., -1., 5.}, {1., -1., 6.}, {-1., 1., 6.}, {1., 1., 5.}};
  std::vector<std::shared_ptr<Residual>> residuals;
  for (int i = 0; i < 48; ++i) {
    const double t  = (i + 0.5) * 0.05;
    const auto pose = reference(t);

    // Differentiate world positions independently of the accelerometer's body-twist model.
    constexpr double h = 1e-4;
    const auto prev    = reference(t - h);
    const auto next    = reference(t + h);
    const Vec3d a_W    = (next.r3() - 2. * pose.r3() + prev.r3()) / (h * h);
    const Vec3d force  = pose.so3().inverse() * (a_W + Vec3d{0., 0., 9.81});
    const Vec3d rate   = (prev.so3().inverse() * next.so3()).log() / (2. * h);
    residuals.push_back(std::make_shared<AccelerationResidual>(acc, t, force));
    residuals.push_back(std::make_shared<RateResidual>(gyro, t, rate));

    if (i % 4 != 2) { continue; }
    for (const auto & point : landmarks) {
      const Vec3d p = (pose * P_BC).inverse() * point;
      ASSERT_GT(p.z(), 0.);
      const Vec2d pixel = 400. * p.head<2>() / p.z() + Vec2d{320., 240.};
      residuals.push_back(
        std::make_shared<LandmarkPixelResidual>(camera, ConstantExpr<Vec3d>::Create(point), t - offset, pixel));
    }
  }

  Problem problem(residuals);
  auto x = problem.x0();
  minimize<diff::Type::Analytic>(problem, wrt(x), MinimizeOptions{.max_iter = 50});
  EXPECT_LT(problem(x).norm(), 1e-5);
  const auto values = problem.value_map(x);
  const SE3d error  = P_BC.inverse() * values.at(mount.get()).get<SE3d>();
  EXPECT_LT(error.r3().norm(), 1e-5);
  EXPECT_LT(error.so3().log().norm(), 1e-5);
  EXPECT_NEAR(values.at(delay.get()).get<double>(), offset, 1e-5);
  for (std::size_t i = 0; i < knots.size(); ++i) {
    EXPECT_LT((truth[i].inverse() * values.at(knots[i].get()).get<SE3d>()).log().norm(), 1e-5);
  }
}
