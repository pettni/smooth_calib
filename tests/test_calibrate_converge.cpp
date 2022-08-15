// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <numbers>

#include <gtest/gtest.h>
#include <smooth/se3.hpp>
#include <smooth/spline/bspline.hpp>

#include "smooth/calib/calibrator.hpp"
#include "smooth/calib/imu/integration.hpp"
#include "smooth/calib/residuals/measurements/dynamics_measurement.hpp"
#include "smooth/calib/residuals/measurements/landmark_pixel.hpp"
#include "smooth/calib/residuals/prior_residual.hpp"
#include "smooth/calib/sensors/autodiff_dynamics.hpp"
#include "smooth/calib/solver/solver.hpp"
#include "smooth/calib/visualizer.hpp"

using namespace smooth;
using namespace smooth::calib;

/**
 * @brief Sample a random spline and generate dynamics residuals.
 */
class CalibrateTest : public ::testing::Test
{
protected:
  static constexpr auto kSplinePts = 4;
  static constexpr auto kSplineDt  = 2;
  static constexpr auto kInitNoise = 0.;

  void SetUp() override
  {
    std::srand(5);

    // create a random spline
    std::vector<SE3d> xs{SE3d::Identity()};
    for (auto i = 0u; i < kSplinePts; ++i) {
      xs.push_back(xs.back() + 0.5 * Tangent<SE3d>::Random());
    }
    m_spline = BSpline<3, SE3d>(0, kSplineDt, xs);

    const auto dynamics = [&]<typename T>(
                            const T & t,
                            const SE3<T> &,
                            const Tangent<SE3<T>> &,
                            const Eigen::VectorX<T> &) -> Tangent<SE3<T>> {
      Tangent<SE3<T>> vel, acc;
      m_spline.template operator()<T>(t, vel, acc);
      return acc;
    };

    // add dynamics "sensor"
    auto sensor = std::make_shared<AutodiffDynamics<decltype(dynamics)>>("dyn_sensor", 0, dynamics);
    // fix sensor position to identity
    sensor->P_BS()->prior_std().setConstant(-1);

    // add dynamics residuals
    for (auto t = m_spline.t_min(); t < m_spline.t_max(); t += 0.25) {
      auto residual_t = std::make_shared<DynamicsMeasurement>(
        sensor, t, Eigen::VectorXd::Constant(6, 1.).asDiagonal());
      m_residuals.push_back(residual_t);
    }

    // define a motion prior: ground truth + noise
    m_motion_prior = [&](double t) -> SE3d {
      return m_spline(t) + kInitNoise * Tangent<SE3d>::Random();
    };
  }

  Calibrator::Config m_cal_cfg{
    .variable_manager =
      {
        .kin_dt                  = 0.5,
        .fix_initial_translation = true,
        .fix_initial_orientation = true,
      },
  };

  SolveOptions m_sol_cfg{
    .strat    = StrategyType::Ceres,
    .ptol     = 1e-7,
    .ftol     = 1e-7,
    .max_iter = 500,
    .verbose  = true,
  };

  BSpline<3, SE3d> m_spline;
  std::vector<std::shared_ptr<const Residual>> m_residuals;
  std::function<SE3d(double)> m_motion_prior;
};

TEST_F(CalibrateTest, MotionOnly)
{
  Calibrator cal{m_residuals, m_motion_prior, m_cal_cfg};
  auto x = cal.get_x0();
  solve(cal, wrt(x), m_sol_cfg);

  for (double t = m_spline.t_min() + 0.5; t < m_spline.t_max(); ++t) {
    Tangent<SE3d> vel_spl, acc_spl;
    m_spline(t, vel_spl, acc_spl);

    Tangent<SE3d> vel_sol, acc_sol;
    cal.vm().P_WB(t, vel_sol, acc_sol);

    ASSERT_LE((acc_spl - acc_sol).norm(), 1e-2);
  }
}

TEST_F(CalibrateTest, Landmark)
{
  // rng
  std::default_random_engine rng(5);

  // fixed landmark
  auto landmark = Var<VecXd>::CreateFixed(10 * VecXd::Random(3));

  // camera sensor
  auto camera                 = std::make_shared<Camera>();
  camera->P_BS()->prior_val() = SE3d::Random();
  camera->t_BS()->prior_val() = 0.;
  camera->P_BS()->prior_std().setConstant(6, -1);
  camera->t_BS()->prior_std().x() = 1.;
  camera->intr()->prior_std().setConstant(9, -1);

  const SE3d P_BS   = camera->P_BS()->prior_val();
  const double t_BS = 0.02;

  const TangentMap<SE3d> Ad_SB = P_BS.inverse().Ad();
  for (double t_B = m_spline.t_min() + 0.25; t_B + 0.25 < m_spline.t_max(); t_B += 0.1) {
    Tangent<SE3d> v_B, a_B;
    const SE3d P_WB = m_spline(t_B, v_B, a_B);

    const Measurement::EvalData::Kinematics kin{
      .t_S  = -t_BS + t_B,
      .P_WS = P_WB * P_BS,
      .v_S  = Ad_SB * v_B,
      .a_S  = Ad_SB * a_B,
    };
    auto measurement = std::make_shared<LandMarkPixel>(camera, landmark);
    measurement->sample_inplace(kin, VecXd{{0.0, 0.0}}, rng, VecXd{{0.01, 0.01}});
    m_residuals.push_back(measurement);
  }

  Calibrator cal{m_residuals, m_motion_prior, m_cal_cfg};
  auto x = cal.get_x0();
  solve(cal, wrt(x), m_sol_cfg);

  for (double t = m_spline.t_min() + 0.5; t < m_spline.t_max(); ++t) {
    Tangent<SE3d> vel_spl, acc_spl;
    m_spline(t, vel_spl, acc_spl);

    Tangent<SE3d> vel_sol, acc_sol;
    cal.vm().P_WB(t, vel_sol, acc_sol);

    ASSERT_LE((acc_spl - acc_sol).norm(), 1e-2);
  }

  ASSERT_NEAR(t_BS, cal.vm().get_val<double>(camera->t_BS().get()), 1e-3);
}
