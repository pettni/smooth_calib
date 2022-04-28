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

#include <smooth/calib/sensors/accelerometer.hpp>
#include <smooth/calib/sensors/camera.hpp>
#include <smooth/calib/sensors/gyro.hpp>

TEST(Sensors, CreateGyro) { ASSERT_NO_THROW(std::make_shared<smooth::calib::Gyro>()); }

TEST(Sensors, CreateAccelerometer)
{
  ASSERT_NO_THROW(std::make_shared<smooth::calib::Accelerometer>());
}

TEST(Sensors, SampleGyro)
{
  auto sensor = std::make_shared<smooth::calib::Gyro>();
  auto meas   = std::make_shared<smooth::calib::GyroMeasurement>();
  auto kin    = smooth::calib::EvalData::Kinematics{
       .t_S  = 0,
       .P_WS = smooth::SE3d::Identity(),
       .v_S  = smooth::Tangent<smooth::SE3d>::Zero(),
       .a_S  = smooth::Tangent<smooth::SE3d>::Zero(),
  };

  ASSERT_ANY_THROW(smooth::calib::sample_sensor(sensor, meas, kin, Eigen::VectorXd{{1, 1}}));
  ASSERT_NO_THROW(smooth::calib::sample_sensor(sensor, meas, kin, Eigen::VectorXd{{1, 1, 1}}));

  auto sample = smooth::calib::sample_sensor(sensor, meas, kin, Eigen::VectorXd{{1, 1, 1}});
  ASSERT_EQ(sample.y.size(), meas->n_y());
  ASSERT_EQ(sample.sqrt_inv.cols(), meas->n_y());
  ASSERT_EQ(sample.sqrt_inv.rows(), meas->n_y());
}

TEST(Sensors, SampleAccelerometer)
{
  auto sensor = std::make_shared<smooth::calib::Accelerometer>();
  auto meas   = std::make_shared<smooth::calib::AccelerometerMeasurement>();
  auto kin    = smooth::calib::EvalData::Kinematics{
       .t_S  = 0,
       .P_WS = smooth::SE3d::Identity(),
       .v_S  = smooth::Tangent<smooth::SE3d>::Zero(),
       .a_S  = smooth::Tangent<smooth::SE3d>::Zero(),
  };

  ASSERT_ANY_THROW(smooth::calib::sample_sensor(sensor, meas, kin, Eigen::VectorXd{{1, 1}}));
  ASSERT_NO_THROW(smooth::calib::sample_sensor(sensor, meas, kin, Eigen::VectorXd{{1, 1, 1}}));

  auto sample = smooth::calib::sample_sensor(sensor, meas, kin, Eigen::VectorXd{{1, 1, 1}});
  ASSERT_EQ(sample.y.size(), meas->n_y());
  ASSERT_EQ(sample.sqrt_inv.cols(), meas->n_y());
  ASSERT_EQ(sample.sqrt_inv.rows(), meas->n_y());
}

TEST(Sensors, SampleCamera)
{
  auto sensor = std::make_shared<smooth::calib::Camera>();
  auto meas = std::make_shared<smooth::calib::CameraLandmarkMeasurement>(Eigen::Vector3d{1, 2, 3});
  auto kin  = smooth::calib::EvalData::Kinematics{
     .t_S  = 0,
     .P_WS = smooth::SE3d::Identity(),
     .v_S  = smooth::Tangent<smooth::SE3d>::Zero(),
     .a_S  = smooth::Tangent<smooth::SE3d>::Zero(),
  };

  ASSERT_ANY_THROW(smooth::calib::sample_sensor(sensor, meas, kin, Eigen::VectorXd{{1, 1, 1}}));
  ASSERT_NO_THROW(smooth::calib::sample_sensor(sensor, meas, kin, Eigen::VectorXd{{1, 1}}));

  auto sample = smooth::calib::sample_sensor(sensor, meas, kin, Eigen::VectorXd{{1, 1}});
  ASSERT_EQ(sample.y.size(), meas->n_y());
  ASSERT_EQ(sample.sqrt_inv.cols(), meas->n_y());
  ASSERT_EQ(sample.sqrt_inv.rows(), meas->n_y());
}
