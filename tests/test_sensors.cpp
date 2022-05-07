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

#include "smooth/calib/calibrate.hpp"
#include <gtest/gtest.h>

#include <smooth/diff.hpp>

#include <smooth/calib/sensors/accelerometer.hpp>
#include <smooth/calib/sensors/camera.hpp>
#include <smooth/calib/sensors/gyro.hpp>

using namespace smooth::calib;

TEST(Sensors, CreateGyro) { ASSERT_NO_THROW(std::make_shared<Gyro>()); }

TEST(Sensors, CreateAccelerometer) { ASSERT_NO_THROW(std::make_shared<Accelerometer>()); }

void test_sample(std::shared_ptr<Sensor> sens, std::shared_ptr<Measurement> meas)
{
  EvalData::Kinematics kin{
    .t_S  = 0,
    .P_WS = smooth::SE3d::Identity(),
    .v_S  = smooth::Tangent<smooth::SE3d>::Zero(),
    .a_S  = smooth::Tangent<smooth::SE3d>::Zero(),
  };
  const auto ny = meas->n_y();

  ASSERT_ANY_THROW(sample_sensor(sens, meas, kin, Eigen::VectorXd::Ones(ny + 1)));
  ASSERT_NO_THROW(sample_sensor(sens, meas, kin, Eigen::VectorXd::Ones(ny)));

  auto sample = sample_sensor(sens, meas, kin, Eigen::VectorXd::Ones(ny));
  ASSERT_EQ(sample.y.size(), ny);
  ASSERT_EQ(sample.sqrt_inv.cols(), ny);
  ASSERT_EQ(sample.sqrt_inv.rows(), ny);

  ASSERT_FALSE(sample.y.hasNaN());
}

TEST(SampleSensor, Gyro)
{
  auto sens = std::make_shared<Gyro>();
  auto meas = std::make_shared<GyroMeasurement>();

  test_sample(sens, meas);
}

TEST(SampleSensor, Accelerometer)
{
  auto sens = std::make_shared<Accelerometer>();
  auto meas = std::make_shared<AccelerometerMeasurement>();

  test_sample(sens, meas);
}

TEST(SampleSensor, Camera)
{
  auto sens = std::make_shared<Camera>();
  auto meas = std::make_shared<CameraLandmarkMeasurement>(Eigen::Vector3d{1, 2, 3});

  test_sample(sens, meas);
}

void test_calib(std::shared_ptr<Sensor> sens, std::shared_ptr<Measurement> meas)
{
  using namespace smooth;

  const auto ny = meas->n_y();

  EvalData::Kinematics kin{
    .t_S  = 0,
    .P_WS = smooth::SE3d::Identity(),
    .v_S  = smooth::Tangent<smooth::SE3d>::Zero(),
    .a_S  = smooth::Tangent<smooth::SE3d>::Zero(),
  };

  std::vector<Sample> samples{
    sample_sensor(sens, meas, kin, Eigen::VectorXd::Constant(ny, 0.1)),
  };

  std::cout << "SAMPLE: " << samples[0].y << std::endl;

  sens->var_t_BS_std = -1;  // don't touch dt's to not mess up spline

  Calibrator cal(samples);

  auto [v_rn, v_so3, v_se3] = cal.get_x0();

  // randomize variables
  for (auto & x : v_se3) { x.setRandom(); }
  for (auto & x : v_so3) { x.setRandom(); }
  for (auto & x : v_rn) { x.setRandom(); }

  const auto J_ana = cal.J({v_rn, v_so3, v_se3});
  std::cout << "Analyic:" << std::endl;
  std::cout << Eigen::MatrixXd(J_ana) << std::endl;

  const auto f_diff      = [&](auto &&... xs) { return std::invoke(cal, std::make_tuple(xs...)); };
  const auto [u_, J_num] = diff::dr<1, diff::Type::Numerical>(f_diff, wrt(v_rn, v_so3, v_se3));

  std::cout << "Numerical:" << std::endl;
  std::cout << J_num << std::endl;
  ASSERT_TRUE(Eigen::MatrixXd(J_ana).isApprox(J_num, 1e-6));
}

TEST(SensorCalib, Gyro)
{
  auto sens = std::make_shared<Gyro>();
  auto meas = std::make_shared<GyroMeasurement>();

  test_calib(sens, meas);
}

TEST(SensorCalib, Accelerometer)
{
  auto sens = std::make_shared<Accelerometer>();
  auto meas = std::make_shared<AccelerometerMeasurement>();

  test_calib(sens, meas);
}

TEST(SensorCalib, Camera)
{
  auto sens = std::make_shared<Camera>();
  auto meas = std::make_shared<CameraLandmarkMeasurement>(Eigen::Vector3d{1, 2, 3});

  test_calib(sens, meas);
}
