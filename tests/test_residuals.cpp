// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>
#include <smooth/calib/calibrator.hpp>
#include <smooth/calib/losses/huber.hpp>
#include <smooth/calib/losses/square.hpp>
#include <smooth/calib/residuals/measurements/acceleration.hpp>
#include <smooth/calib/residuals/measurements/dynamics_measurement.hpp>
#include <smooth/calib/residuals/measurements/landmark_pixel.hpp>
#include <smooth/calib/residuals/measurements/magnetic_field.hpp>
#include <smooth/calib/residuals/measurements/rate.hpp>
#include <smooth/calib/residuals/ndt_residual.hpp>
#include <smooth/calib/residuals/prior_residual.hpp>
#include <smooth/calib/sensors/autodiff_dynamics.hpp>
#include <smooth/diff.hpp>

using namespace smooth;
using namespace smooth::calib;

namespace {

template<class... Ts>
struct overloaded : Ts...
{
  using Ts::operator()...;
};

using TestValueType = std::tuple<std::shared_ptr<Residual>, std::string>;

class ResidualTest : public ::testing::TestWithParam<TestValueType>
{
public:
  void SetUp() override
  {
    std::srand(10);
    auto r    = std::get<0>(GetParam());
    auto traj = create_and_set_trajectory_var({r}, 0.5);

    cal = std::make_shared<Calibrator>(std::vector{r});

    xs = cal->get_x0();
  }

protected:
  void randomize()
  {
    for (auto & x : xs) {
      std::visit(
        overloaded{
          [](Eigen::VectorXd & var) {
            var.setRandom();
            var = var + Eigen::VectorXd::Constant(var.size(), 1.001);  // avoid zero
            var *= 0.1;
          },
          [](auto & var) { var.setRandom(); },
        },
        x);
    }
  }

  std::shared_ptr<Calibrator> cal;
  std::vector<RedVarVariant> xs;
};

/// @brief Check that value of residual does not have nans
TEST_P(ResidualTest, Value)
{
  for (auto i = 0u; i < 5; ++i) {
    randomize();
    const auto rval = (*cal)(xs);
    ASSERT_TRUE(!rval.hasNaN());
  }
}

/// @brief Check that coefficient-wise loss is the same for no loss function
TEST_P(ResidualTest, CoefWise)
{
  auto residual = std::get<0>(GetParam());

  for (auto i = 0u; i < 5; ++i) {
    randomize();
    const auto lval1 = (*cal).loss(xs);
    residual->set_loss_function(std::make_shared<SquareLoss>(1.), true);
    const auto lval2 = (*cal).loss(xs);
    residual->set_loss_function(nullptr);
    ASSERT_DOUBLE_EQ(lval1, lval2);
  }
}

/// @brief Check derivative of residual by comparing with numerical derivative
TEST_P(ResidualTest, Derivative)
{
  using namespace smooth;

  for (auto i = 0u; i < 5; ++i) {
    randomize();
    const auto J_ana       = cal->jacobian(xs);
    const auto [u_, J_num] = diff::dr<1, diff::Type::Numerical>(*cal, wrt(xs));
    ASSERT_TRUE(Eigen::MatrixXd(J_ana).isApprox(J_num, 1e-4));
  }
}

TEST_P(ResidualTest, HuberLoss)
{
  using namespace smooth;
  static constexpr double scaling = 1.5;

  auto residual = std::get<0>(GetParam());
  residual->set_loss_function(std::make_unique<HuberLoss>(scaling));

  for (auto i = 0u; i < 5; ++i) {
    randomize();

    const auto f_diff      = [&](const auto & var) { return cal->loss(var); };
    const auto [u_, J_num] = diff::dr<1, diff::Type::Numerical>(f_diff, wrt(xs));

    const Eigen::VectorXd rtilde(cal->operator()(xs));
    const Eigen::MatrixXd Jtilde(cal->jacobian(xs));

    // expect derivative of 0.5 rho(r'r)  to be rtilde' Jtilde
    ASSERT_TRUE((rtilde.transpose() * Jtilde).isApprox(J_num, 1e-4));
  }

  residual->set_loss_function(nullptr);
}

TEST_P(ResidualTest, HuberLossCoefWise)
{
  using namespace smooth;
  static constexpr double scaling = 1.5;

  auto residual = std::get<0>(GetParam());
  residual->set_loss_function(std::make_shared<HuberLoss>(scaling), true);

  for (auto i = 0u; i < 5; ++i) {
    randomize();

    const auto f_diff      = [&](const auto & var) { return cal->loss(var); };
    const auto [u_, J_num] = diff::dr<1, diff::Type::Numerical>(f_diff, wrt(xs));

    const Eigen::VectorXd rtilde(cal->operator()(xs));
    const Eigen::MatrixXd Jtilde(cal->jacobian(xs));

    // expect derivative of 0.5 rho(r'r)  to be rtilde' Jtilde
    ASSERT_TRUE((rtilde.transpose() * Jtilde).isApprox(J_num, 1e-4));
  }

  residual->set_loss_function(nullptr);
}

/// @brief Generate residuals for testing
const auto test_values = []() -> std::vector<TestValueType> {
  using namespace smooth;

  std::srand(5);
  std::default_random_engine rng(5);

  std::vector<TestValueType> ret;

  /// PRIOR RESIDUALS

  auto var_rn  = std::make_shared<Var<VecXd>>(VecXd::Ones(7), VecXd{{1, 2, 3, 4, 5, 6, 7}});
  auto var_se3 = std::make_shared<Var<SE3d>>(SE3d::Random(), VecXd{{1, 2, 3, 4, 5, 6}});

  ret.push_back({std::make_shared<PriorResidual>(var_rn), "prior_rn"});
  ret.push_back({std::make_shared<PriorResidual>(var_se3), "prior_se3"});

  /// NDT RESIDUALS

  auto lidar = std::make_shared<Lidar>();
  std::vector<NdtResidual::StampedPoint> pcl_dynamic;
  std::vector<Eigen::Vector3d> pcl_static;
  for (auto i = 0u; i < 50; ++i) { pcl_dynamic.push_back({.t_S = 0.001 * i, .p_S = Eigen::Vector3d::Random()}); }
  for (auto i = 0u; i < 50; ++i) { pcl_static.push_back(Eigen::Vector3d::Random()); }

  ret.push_back({
    std::make_shared<NdtResidual>(
      lidar,
      pcl_dynamic,
      pcl_static,
      NdtResidual::Settings{
        .num_nns       = 10,
        .pt_separation = 10,
      }),
    "ndt",
  });

  /// MEASUREMENT RESIDUALS

  const Measurement::EvalData::Kinematics kin{
    .t_S  = 0,
    .P_WS = SE3d::Random(),
    .v_S  = Tangent<SE3d>::Random(),
    .a_S  = Tangent<SE3d>::Random(),
  };

  // sensors
  auto acc = std::make_shared<Accelerometer>();
  auto gyr = std::make_shared<Gyro>();
  auto cam = std::make_shared<Camera>();
  auto mag = std::make_shared<Magnetometer>();
  gyr->set_P_BS(acc->P_BS());
  gyr->set_t_BS(acc->t_BS());
  gyr->set_intr(acc->intr());

  // extra vars
  auto lm = std::make_shared<Var<VecXd>>(VecXd{{1, 2, 3}}, VecXd::Ones(3));

  // create and sample measurements
  auto rate_res = std::make_shared<Rate>(gyr);
  rate_res->sample_inplace(kin, VecXd::Ones(rate_res->n_y()), rng);
  auto acc_res = std::make_shared<Acceleration>(acc);
  acc_res->sample_inplace(kin, VecXd::Ones(acc_res->n_y()), rng);
  auto mag_res = std::make_shared<MagneticField>(mag);
  mag_res->sample_inplace(kin, VecXd::Ones(mag_res->n_y()), rng);
  auto landmark_res = std::make_shared<LandMarkPixel>(cam, lm);
  landmark_res->sample_inplace(kin, VecXd::Ones(landmark_res->n_y()), rng);

  ret.push_back({rate_res, "rate"});
  ret.push_back({acc_res, "acc"});
  ret.push_back({mag_res, "mag"});
  ret.push_back({landmark_res, "landmark"});

  /// DYNAMICS RESIDUAL

  const auto f = []<typename T>(const T, const SE3<T> & x, const Eigen::Vector<T, 6> & v, const Eigen::VectorX<T> & phi)
    -> Eigen::Vector<T, 6> { return x.log() + v.cwiseProduct(phi); };

  auto dyn = std::make_shared<smooth::calib::AutodiffDynamics<decltype(f)>>("ad_dyn", 6, f);

  ret.push_back({std::make_shared<DynamicsMeasurement>(dyn, 0), "dyn0"});
  ret.push_back({std::make_shared<DynamicsMeasurement>(dyn, 1), "dyn1"});

  return ret;
};

const auto test_names = [](const testing::TestParamInfo<ResidualTest::ParamType> & info) {
  return std::get<1>(info.param);
};

INSTANTIATE_TEST_SUITE_P(ResidualTestSuite, ResidualTest, testing::ValuesIn(test_values()), test_names);

}  // namespace
