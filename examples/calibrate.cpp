#include <smooth/optim.hpp>
#include <smooth/se3.hpp>
#include <smooth/spline/bspline.hpp>

#include <smooth/calib/calibrator.hpp>
#include <smooth/calib/residuals/measurements/acceleration.hpp>
#include <smooth/calib/residuals/measurements/landmark_pixel.hpp>
#include <smooth/calib/residuals/measurements/rate.hpp>
#include <smooth/calib/residuals/prior_residual.hpp>

#include <ranges>

using namespace smooth;
using namespace smooth::calib;

template<typename Meas>
std::vector<std::shared_ptr<Residual>> sample_sensor(
  const BSpline<5, SE3d> & spline,
  const double dt,
  const auto & sensor,
  const SE3d & P_BS,
  const double t_BS,
  const Eigen::VectorXd & std,
  auto &&... args)
{
  std::vector<std::shared_ptr<Residual>> ret;

  const SE3d P_BS_mem         = sensor->P_BS()->prior_val();
  sensor->P_BS()->prior_val() = P_BS;

  TangentMap<SE3d> Ad_SB = P_BS.inverse().Ad();
  for (double t_B = spline.t_min(); t_B < spline.t_max(); t_B += dt) {
    double t_S = -t_BS + t_B;

    Tangent<SE3d> v_B, a_B;
    const SE3d P_WB = spline(t_B, v_B, a_B);

    Measurement::EvalData::Kinematics kin{
      .t_S  = -t_BS + t_B,
      .P_WS = P_WB * P_BS,
      .v_S  = Ad_SB * v_B,
      .a_S  = Ad_SB * a_B,
    };

    auto measurement = std::make_shared<Meas>(sensor, args...);
    measurement->sample_inplace(kin, std);
    ret.push_back(measurement);
  }

  sensor->P_BS()->prior_val() = P_BS_mem;

  return ret;
}

int main()
{
  std::srand(5);

  std::cout << "DEFINE ROBOT" << std::endl;

  auto gyro              = std::make_shared<Gyro>();
  const double t_BS_gyro = 0.01;
  const SE3d P_BS_gyro   = SE3d::Random();
  const Eigen::VectorXd std_gyro{{0.01, 0.01, 0.01}};

  auto accelerometer              = std::make_shared<Accelerometer>();
  const double t_BS_accelerometer = -0.01;
  const SE3d P_BS_accelerometer   = SE3d::Random();
  const Eigen::VectorXd std_accelerometer{{0.01, 0.01, 0.01}};

  auto camera              = std::make_shared<Camera>();
  const double t_BS_camera = -0.01;
  const SE3d P_BS_camera   = SE3d::Random();
  const Eigen::VectorXd std_camera{{0.01, 0.01}};

  auto landmark1 = std::make_shared<Var<VecXd>>(VecXd{{1, 2, 3}}, VecXd::Ones(3));
  auto landmark2 = std::make_shared<Var<VecXd>>(VecXd{{3, 1, 2}}, VecXd::Ones(3));

  std::cout << "SET PRIORS" << std::endl;

  gyro->P_BS()->prior_std()     = Tangent<SE3d>::Constant(0.1);
  gyro->P_BS()->prior_val()     = (P_BS_gyro + 0.1 * Tangent<SE3d>::Random());
  gyro->t_BS()->prior_std().x() = -0.03;
  gyro->t_BS()->prior_val()     = 0.;
  gyro->intr()->prior_std().setConstant(12, -1);

  accelerometer->P_BS()->prior_std()     = Tangent<SE3d>::Constant(0.1);
  accelerometer->P_BS()->prior_val()     = (P_BS_accelerometer + 0.1 * Tangent<SE3d>::Random());
  accelerometer->t_BS()->prior_std().x() = -0.03;
  accelerometer->t_BS()->prior_val()     = 0.;
  accelerometer->intr()->prior_std().setConstant(12, -1);

  camera->P_BS()->prior_std()     = Tangent<SE3d>::Constant(0.1);
  camera->P_BS()->prior_val()     = (P_BS_camera + 0.1 * Tangent<SE3d>::Random());
  camera->t_BS()->prior_std().x() = -0.03;
  camera->t_BS()->prior_val()     = 0.;
  camera->intr()->prior_std().setConstant(9, -1);

  std::cout << "CREATING SPLINE" << std::endl;

  std::vector<SE3d> xs{SE3d::Identity()};
  for (auto i = 0u; i < 5; ++i) { xs.push_back(xs.back() + Tangent<SE3d>::Random()); }

  BSpline<5, SE3d> spline(0, 2, xs);

  std::cout << "GENERATING MEASUREMENTS" << std::endl;

  using SensorTuple = std::tuple<std::shared_ptr<Sensor>, SE3d, double, Eigen::VectorXd>;

  const auto rate_residuals =
    sample_sensor<Rate>(spline, 0.05, gyro, P_BS_gyro, t_BS_gyro, std_gyro);
  const auto acc_residuals = sample_sensor<Acceleration>(
    spline, 0.05, accelerometer, P_BS_accelerometer, t_BS_accelerometer, std_accelerometer);
  const auto lm1_residuals = sample_sensor<LandMarkPixel>(
    spline, 0.05, camera, P_BS_camera, t_BS_camera, std_camera, landmark1);
  const auto lm2_residuals = sample_sensor<LandMarkPixel>(
    spline, 0.05, camera, P_BS_camera, t_BS_camera, std_camera, landmark2);

  std::vector<std::shared_ptr<const Residual>> residuals;

  std::ranges::copy(rate_residuals, std::back_inserter(residuals));
  // std::ranges::copy(acc_residuals, std::back_inserter(residuals));
  // std::ranges::copy(lm1_residuals, std::back_inserter(residuals));
  // std::ranges::copy(lm2_residuals, std::back_inserter(residuals));
  residuals.push_back(std::make_shared<PriorResidual>(gyro->P_BS()));
  residuals.push_back(std::make_shared<PriorResidual>(accelerometer->P_BS()));
  residuals.push_back(std::make_shared<PriorResidual>(camera->P_BS()));
  // residuals.push_back(std::make_shared<PriorResidual>(gyro->t_BS()));
  // residuals.push_back(std::make_shared<PriorResidual>(accelerometer->t_BS()));
  // residuals.push_back(std::make_shared<PriorResidual>(camera->t_BS()));

  std::cout << "CALIBRATING" << std::endl;

  MinimizeOptions opts{
    .max_iter = 2,
    .verbose  = true,
  };

  Calibrator calib(residuals);
  auto x = calib.get_x0();

  std::cout << "Initial residuals: " << calib(x).transpose() << std::endl;

  // test derivative
  const auto [U, J_num] = diff::dr<1, diff::Type::Numerical>(calib, wrt(x));
  const auto J_ana      = calib.jacobian(x);

  std::cout << (Eigen::MatrixXd(J_ana) - J_num).maxCoeff() << std::endl;

  minimize<diff::Type::Analytic>(calib, wrt(x), opts);
}
