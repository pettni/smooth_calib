// smooth_calib: Robot Sensor Calibration
// https://github.com/pettni/smooth
//
// Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//
// Copyright (c) 2021 Petter Nilsson
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

#include <gtest/gtest.h>

#include <smooth/diff.hpp>

#include <smooth/calib/calibrate.hpp>
#include <smooth/calib/sensors/accelerometer.hpp>
#include <smooth/calib/sensors/camera.hpp>
#include <smooth/calib/sensors/gyro.hpp>

#include "sample.hpp"

using namespace smooth::calib;

namespace {

using TestValueType = std::pair<std::shared_ptr<Measurement>, std::shared_ptr<Sensor>>;

class SensorTest : public ::testing::TestWithParam<TestValueType>
{
public:
  void SetUp() override
  {
    std::tie(meas, sens) = GetParam();
    ny                   = meas->n_y();

    data = {
      .kin =
        {
          .t_S  = 0,
          .P_WS = smooth::SE3d::Random(),
          .v_S  = smooth::Tangent<smooth::SE3d>::Random(),
          .a_S  = smooth::Tangent<smooth::SE3d>::Random(),
        },
      .intr = sens->var_intr_prior,
      .meas = meas->var_meas_prior,
    };
  }

protected:
  EvalData data;
  std::shared_ptr<Measurement> meas;
  std::shared_ptr<Sensor> sens;
  int ny;
};

TEST_P(SensorTest, Sample)
{
  ASSERT_ANY_THROW(sample_sensor(sens, meas, data, Eigen::VectorXd::Ones(ny + 1)));
  ASSERT_NO_THROW(sample_sensor(sens, meas, data, Eigen::VectorXd::Ones(ny)));

  auto sample = sample_sensor(sens, meas, data, Eigen::VectorXd::Ones(ny));
  ASSERT_EQ(sample.y.size(), ny);
  ASSERT_EQ(sample.sqrt_inv.cols(), ny);
  ASSERT_EQ(sample.sqrt_inv.rows(), ny);

  ASSERT_FALSE(sample.y.hasNaN());
}

TEST_P(SensorTest, CalibDerivative)
{
  using namespace smooth;

  // freeze dt's to not mess up spline
  sens->var_t_BS_std = -1;

  Calibrator cal({sample_sensor(sens, meas, data, Eigen::VectorXd::Constant(ny, 0.1))});

  // extract variables
  auto [v_rn, v_so3, v_se3] = cal.get_x0();

  for (auto i = 0u; i < 5; ++i) {
    // randomize variables
    for (auto & x : v_se3) { x.setRandom(); }
    for (auto & x : v_so3) { x.setRandom(); }
    for (auto & x : v_rn) { x.setRandom(); }

    const auto J_ana = cal.J({v_rn, v_so3, v_se3});

    const auto f_diff = [&cal](auto &&... xs) { return std::invoke(cal, std::make_tuple(xs...)); };
    const auto [u_, J_num] = diff::dr<1, diff::Type::Numerical>(f_diff, wrt(v_rn, v_so3, v_se3));

    ASSERT_TRUE(Eigen::MatrixXd(J_ana).isApprox(J_num, 1e-6));
  }
}

const auto test_values = []() -> std::vector<TestValueType> {
  return {
    {
      std::make_shared<GyroMeasurement>(),
      std::make_shared<Gyro>("Gyro"),
    },
    {
      std::make_shared<AccelerometerMeasurement>(),
      std::make_shared<Accelerometer>("Accelerometer"),
    },
    {
      std::make_shared<CameraLandmarkMeasurement>(Eigen::Vector3d{1, 2, 3}),
      std::make_shared<Camera>("Camera"),
    },
  };
}();

const auto test_names = [](const testing::TestParamInfo<SensorTest::ParamType> & info) {
  const auto sens = std::get<1>(info.param);
  return sens->name();
};

INSTANTIATE_TEST_SUITE_P(MySuite, SensorTest, testing::ValuesIn(test_values), test_names);

}  // namespace
