#include <chrono>
#include <ranges>
#include <thread>

#include <fmt/format.h>
#include <fmt/ostream.h>
#include <smooth/calib/calibrator.hpp>
#include <smooth/calib/residuals/measurements/acceleration.hpp>
#include <smooth/calib/residuals/measurements/landmark_pixel.hpp>
#include <smooth/calib/residuals/measurements/rate.hpp>
#include <smooth/calib/residuals/prior_residual.hpp>
#include <smooth/calib/solver/solver.hpp>
#include <smooth/calib/visualizer.hpp>
#include <smooth/se3.hpp>
#include <smooth/spline/bspline.hpp>

using namespace smooth;
using namespace smooth::calib;

template<typename Meas>
std::vector<std::shared_ptr<Residual>> sample(
  const BSpline<5, SE3d> & spline,
  const double dt,
  const auto & sensor,
  const SE3d & P_BS,
  const double t_BS,
  const VecXd & std,
  std::default_random_engine & rng,
  auto &&... args)
{
  std::vector<std::shared_ptr<Residual>> ret;

  const SE3d P_BS_mem         = sensor->P_BS()->prior_val();
  sensor->P_BS()->prior_val() = P_BS;

  const TangentMap<SE3d> Ad_SB = P_BS.inverse().Ad();
  for (double t_B = spline.t_min(); t_B < spline.t_max(); t_B += dt) {
    Tangent<SE3d> v_B, a_B;
    const SE3d P_WB = spline(t_B, v_B, a_B);

    const Measurement::EvalData::Kinematics kin{
      .t_S  = -t_BS + t_B,
      .P_WS = P_WB * P_BS,
      .v_S  = Ad_SB * v_B,
      .a_S  = Ad_SB * a_B,
    };

    auto measurement = std::make_shared<Meas>(sensor, args...);
    measurement->sample_inplace(kin, std, rng);
    ret.push_back(measurement);
  }

  sensor->P_BS()->prior_val() = P_BS_mem;

  return ret;
}

int main()
{
  static constexpr auto kSplinePts = 20;
  static constexpr auto kSplineDt  = 0.5;
  static constexpr auto kImuDt     = 0.05;
  static constexpr auto kCamDt     = 0.2;

  std::srand(5);
  std::default_random_engine rng(5);

  const double t_BS_imu = 0.0;
  const SE3d P_BS_imu   = SE3d::Random();
  const VecXd std_imu   = VecXd{{0.01, 0.01, 0.01}};

  const double t_BS_cam = 0.0;
  const SE3d P_BS_cam   = SE3d::Random();
  const VecXd std_cam   = VecXd{{0.01, 0.01}};

  auto gyro   = std::make_shared<Gyro>();
  auto acce   = std::make_shared<Accelerometer>();
  auto camera = std::make_shared<Camera>();

  std::vector<std::shared_ptr<Var<VecXd>>> landmarks;
  for (auto i = 0u; i < 10; ++i) {
    landmarks.push_back(std::make_shared<Var<VecXd>>(10 * VecXd::Random(3), 0.1 * VecXd::Ones(3)));
  }

  // share extrinsic variables to make iMU
  gyro->set_P_BS(acce->P_BS());
  gyro->set_t_BS(acce->t_BS());

  gyro->P_BS()->prior_val()     = P_BS_imu;
  gyro->P_BS()->prior_std()     = Tangent<SE3d>::Constant(0.1);
  gyro->t_BS()->prior_val()     = t_BS_imu;
  gyro->t_BS()->prior_std().x() = -1;
  gyro->intr()->prior_std().setConstant(12, -1);
  acce->intr()->prior_std().setConstant(12, -1);

  camera->P_BS()->prior_val()     = P_BS_cam;
  camera->P_BS()->prior_std()     = Tangent<SE3d>::Constant(0.1);
  camera->t_BS()->prior_val()     = t_BS_cam;
  camera->t_BS()->prior_std().x() = -1;
  camera->intr()->prior_std().setConstant(9, -1);

  std::vector<SE3d> xs{SE3d::Identity()};
  for (auto i = 0u; i < kSplinePts; ++i) {
    xs.push_back(xs.back() + 0.5 * Tangent<SE3d>{1, 0, 0, 0, 0, 1});
  }
  const BSpline<5, SE3d> spline(0, kSplineDt, xs);

  std::vector<std::shared_ptr<const Residual>> residuals{
    std::make_shared<PriorResidual>(gyro->P_BS()),
    std::make_shared<PriorResidual>(gyro->t_BS()),
    std::make_shared<PriorResidual>(camera->P_BS()),
    std::make_shared<PriorResidual>(camera->t_BS()),
  };

  const auto rate_res = sample<Rate>(spline, kImuDt, gyro, P_BS_imu, t_BS_imu, std_imu, rng);
  std::ranges::copy(rate_res, std::back_inserter(residuals));
  const auto acc_res = sample<Acceleration>(spline, kImuDt, acce, P_BS_imu, t_BS_imu, std_imu, rng);
  std::ranges::copy(acc_res, std::back_inserter(residuals));
  for (const auto & landmark : landmarks) {
    const auto lm_res =
      sample<LandMarkPixel>(spline, kCamDt, camera, P_BS_cam, t_BS_cam, std_cam, rng, landmark);
    std::ranges::copy(lm_res, std::back_inserter(residuals));
  }

  const SolveOptions opts{
    .strat    = StrategyType::Ceres,
    .ptol     = 1e-7,
    .ftol     = 1e-7,
    .max_iter = 500,
    .verbose  = true,
  };

  Calibrator cal(residuals, spline);
  auto x0 = cal.get_x0();
  auto x  = x0;

  Visualizer viz{
    {gyro, camera},
    residuals,
    Visualizer::Config{
      .dt                = 0.1,
      .wait_for_keypress = true,
    },
  };
  viz.update(cal.vm());

  auto callback = [&](const auto & x_cur) { viz.update(cal.vm()); };

  auto result = solve(cal, wrt(x), callback, opts);

  fmt::print("{:=^60}\n", "  IMU  ");
  fmt::print("t_BS\n");
  fmt::print("  BEFORE: {}\n", std::get<double>(cal.get_var_value(gyro->t_BS().get(), x0)));
  fmt::print("   AFTER: {}\n", std::get<double>(cal.get_var_value(gyro->t_BS().get(), x)));
  fmt::print("   TRUTH: {}\n", t_BS_imu);
  fmt::print("P_BS\n");
  fmt::print("  BEFORE: {}\n", std::get<SE3d>(cal.get_var_value(gyro->P_BS().get(), x0)));
  fmt::print("   AFTER: {}\n", std::get<SE3d>(cal.get_var_value(gyro->P_BS().get(), x)));
  fmt::print("   TRUTH: {}\n", P_BS_imu);
  fmt::print("{:=^60}\n", "  CAMERA  ");
  fmt::print("t_BS\n");
  fmt::print("  BEFORE: {}\n", std::get<double>(cal.get_var_value(camera->t_BS().get(), x0)));
  fmt::print("   AFTER: {}\n", std::get<double>(cal.get_var_value(camera->t_BS().get(), x)));
  fmt::print("   TRUTH: {}\n", t_BS_cam);
  fmt::print("P_BS\n");
  fmt::print("  BEFORE: {}\n", std::get<SE3d>(cal.get_var_value(camera->P_BS().get(), x0)));
  fmt::print("   AFTER: {}\n", std::get<SE3d>(cal.get_var_value(camera->P_BS().get(), x)));
  fmt::print("   TRUTH: {}\n", P_BS_cam);
  fmt::print("{:=^60}\n", "");
}
