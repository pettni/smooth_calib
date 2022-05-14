// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>

#include <smooth/diff.hpp>

#include <smooth/calib/calibrator.hpp>
#include <smooth/calib/residuals/measurements/acceleration.hpp>
#include <smooth/calib/residuals/measurements/landmark_pixel.hpp>
#include <smooth/calib/residuals/measurements/rate.hpp>

using namespace smooth::calib;

namespace {

TEST(Camera, Statics)
{
  auto cam = std::make_shared<Camera>("cam");

  Eigen::VectorXd intr        = Eigen::VectorXd::Random(9);
  const Eigen::VectorXd cintr = intr;

  static_assert(std::is_same_v<decltype(Camera::Fx(intr)), double &>);
  static_assert(std::is_same_v<decltype(Camera::Fx(cintr)), const double &>);

  static_assert(
    std::
      is_same_v<decltype(Camera::Distortion(cintr)), Eigen::Ref<const Eigen::Vector<double, 5>>>);

  static_assert(
    std::is_same_v<decltype(Camera::Distortion(intr)), Eigen::Ref<Eigen::Vector<double, 5>>>);

  static_assert(
    std::
      is_same_v<decltype(Camera::Distortion(cintr)), Eigen::Ref<const Eigen::Vector<double, 5>>>);

  ASSERT_TRUE(Camera::Distortion(intr).isApprox(Camera::Distortion(cintr)));
}

using TestValueType = std::shared_ptr<Measurement>;

class SensorTest : public ::testing::TestWithParam<TestValueType>
{
public:
  void SetUp() override
  {
    meas = GetParam();
    ny   = static_cast<int>(meas->n_y());

    kin = {
      .t_S  = 0,
      .P_WS = smooth::SE3d::Random(),
      .v_S  = smooth::Tangent<smooth::SE3d>::Random(),
      .a_S  = smooth::Tangent<smooth::SE3d>::Random(),
    };
  }

protected:
  Measurement::EvalData::Kinematics kin;
  std::shared_ptr<Measurement> meas;
  int ny;
};

TEST_P(SensorTest, Sample)
{
  ASSERT_ANY_THROW(meas->sample_inplace(kin, Eigen::VectorXd::Ones(ny + 1)));
  ASSERT_NO_THROW(meas->sample_inplace(kin, Eigen::VectorXd::Ones(ny)));

  meas->sample_inplace(kin, Eigen::VectorXd::Ones(ny));
  ASSERT_EQ(meas->y().size(), ny);
  ASSERT_FALSE(meas->y().hasNaN());
  ASSERT_EQ(meas->sqrt_inf().cols(), ny);
  ASSERT_EQ(meas->sqrt_inf().rows(), ny);
}

TEST_P(SensorTest, ResidualValue)
{
  using namespace smooth;

  meas->sample_inplace(kin, Eigen::VectorXd::Ones(ny));

  Calibrator cal({meas});

  // extract variables
  auto [v_rn, v_so3, v_se3] = cal.get_x0();

  std::srand(5);

  for (auto i = 0u; i < 5; ++i) {
    // randomize variables
    for (auto & x : v_se3) { x.setRandom(); }
    for (auto & x : v_so3) { x.setRandom(); }
    for (auto & x : v_rn) {
      x.setRandom();
      x *= 0.2;  // limits time deviation
    }

    const auto r = cal(v_rn, v_so3, v_se3);
    ASSERT_TRUE(!r.hasNaN());
  }
}

TEST_P(SensorTest, ResidualDerivative)
{
  using namespace smooth;

  meas->sample_inplace(kin, Eigen::VectorXd::Ones(ny));

  Calibrator cal({meas});

  // extract variables
  auto [v_rn, v_so3, v_se3] = cal.get_x0();

  std::srand(5);

  for (auto i = 0u; i < 5; ++i) {
    // randomize variables
    for (auto & x : v_se3) { x.setRandom(); }
    for (auto & x : v_so3) { x.setRandom(); }
    for (auto & x : v_rn) {
      x.setRandom();
      x *= 0.2;  // limits time deviation
    }

    const auto J_ana       = cal.J(v_rn, v_so3, v_se3);
    const auto [u_, J_num] = diff::dr<1, diff::Type::Numerical>(cal, wrt(v_rn, v_so3, v_se3));

    ASSERT_TRUE(Eigen::MatrixXd(J_ana).isApprox(J_num, 1e-6));
  }
}

const auto test_values = []() -> std::vector<TestValueType> {
  auto acc = std::make_shared<Accelerometer>("acc");
  auto gyr = std::make_shared<Gyro>("gyro");
  auto cam = std::make_shared<Camera>("camera");

  // don't have spline jerk---derivative w.r.t. time for measurement that depend on acceleration
  // are not correct
  acc->t_BS()->prior_std().setConstant(-1);

  auto lm = std::make_shared<Var<VecXd>>(VecXd{{1, 2, 3}}, VecXd::Ones(3));

  return {
    std::make_shared<Rate>(gyr),
    std::make_shared<Acceleration>(acc),
    std::make_shared<LandMarkPixel>(cam, lm),
  };
}();

const auto test_names = [](const testing::TestParamInfo<SensorTest::ParamType> & info) {
  return info.param->sensor()->name();
};

INSTANTIATE_TEST_SUITE_P(MySuite, SensorTest, testing::ValuesIn(test_values), test_names);

}  // namespace
