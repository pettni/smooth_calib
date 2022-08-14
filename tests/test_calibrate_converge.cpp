// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <numbers>

#include <gtest/gtest.h>
#include <smooth/se3.hpp>
#include <smooth/spline/bspline.hpp>

#include "smooth/calib/calibrator.hpp"
#include "smooth/calib/imu/integration.hpp"
#include "smooth/calib/residuals/measurements/dynamics_measurement.hpp"
#include "smooth/calib/sensors/autodiff_dynamics.hpp"
#include "smooth/calib/solver/solver.hpp"
#include "smooth/calib/visualizer.hpp"

using namespace smooth;
using namespace smooth::calib;

/**
 * @brief Dynamics calibration example.
 *
 * Dynamics residuals only constraints acceleration, so there is freedom
 * in position and velocity.
 */
TEST(CalibrateConverge, Motion)
{
  std::srand(5);

  static constexpr auto kSplinePts = 4;
  static constexpr auto kSplineDt  = 2;

  std::vector<SE3d> xs{SE3d::Identity()};
  for (auto i = 0u; i < kSplinePts; ++i) {
    xs.push_back(xs.back() + 0.5 * Tangent<SE3d>::Random());
  }
  const BSpline<3, SE3d> spline(0, kSplineDt, xs);

  const auto dynamics = [&]<typename T>(
                          const T & t,
                          const SE3<T> &,
                          const Tangent<SE3<T>> &,
                          const Eigen::VectorX<T> &) -> Tangent<SE3<T>> {
    Tangent<SE3<T>> vel, acc;
    spline.template operator()<T>(t, vel, acc);
    return acc;
  };

  auto sensor = std::make_shared<AutodiffDynamics<decltype(dynamics)>>("dyn_sensor", 0, dynamics);
  // fix sensor position to identity
  sensor->P_BS()->prior_std().setConstant(-1);

  std::vector<std::shared_ptr<const Residual>> residuals;
  for (auto t = spline.t_min(); t < spline.t_max(); t += 0.25) {
    auto residual_t = std::make_shared<DynamicsMeasurement>(sensor, t);
    residuals.push_back(residual_t);
  }

  std::function<SE3d(double)> motion_prior = [&](double t) -> SE3d {
    return spline(t) + 0.1 * Tangent<SE3d>::Random();
  };

  Calibrator::Config cal_cfg{
    .variable_manager =
      {
        .kin_dt                  = 0.5,
        .fix_initial_translation = true,
        .fix_initial_orientation = true,
      },
  };
  Calibrator cal(residuals, motion_prior, cal_cfg);

  auto x = cal.get_x0();

  const SolveOptions opts{
    .strat    = StrategyType::Ceres,
    .ptol     = 1e-7,
    .ftol     = 1e-7,
    .max_iter = 500,
    .verbose  = true,
  };
  solve(cal, wrt(x), opts);

  // Verify that acceleration of result on interval is fine
  for (double t = spline.t_min() + 0.5; t < spline.t_max(); ++t) {
    Tangent<SE3d> vel_spl, acc_spl;
    spline(t, vel_spl, acc_spl);

    Tangent<SE3d> vel_sol, acc_sol;
    cal.vm().P_WB(t, vel_sol, acc_sol);

    ASSERT_LE((acc_spl - acc_sol).norm(), 1e-2);
  }
}
