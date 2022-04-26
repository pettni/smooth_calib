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

#include <smooth/spline/bspline.hpp>

#include "smooth/calib/calibrate.hpp"
#include "smooth/calib/sensors/accelerometer.hpp"
#include "smooth/calib/sensors/gyro.hpp"

TEST(Calibrate, SplineData)
{
  std::vector<smooth::SE3d> pp{smooth::SE3d::Identity()};

  for (auto i = 0u; i < 20; ++i) {
    pp.push_back(pp.back() + 0.3 * Eigen::Vector<double, 6>::Random());
  }

  smooth::BSpline<5, smooth::SE3d> spline(0, 3, pp);

  auto s1 = std::make_shared<smooth::calib::Accelerometer>("sensor1");
  auto s2 = std::make_shared<smooth::calib::Gyro>("sensor2");

  auto m1 = std::make_shared<smooth::calib::AccelerometerMeasurement>();
  auto m2 = std::make_shared<smooth::calib::GyroMeasurement>();

  const Eigen::VectorXd std{{0.1, 0.1, 0.1}};

  smooth::SE3d P_BS1(smooth::SO3d::Identity(), Eigen::Vector3d{1, 0, 0.5});
  smooth::SE3d P_BS2(smooth::SO3d::rot_x(0.5), Eigen::Vector3d{0, 0.2, 0});

  std::vector<smooth::calib::Sample> samples;

  for (auto t = spline.t_min(); t < spline.t_max(); t += 0.1) {
    smooth::Tangent<smooth::SE3d> vel, acc;
    const auto P_WB = spline(t, vel, acc);

    std::vector<smooth::calib::Spatial> spatial{smooth::calib::Spatial{
      .t    = t,
      .pose = P_WB,
      .vel  = vel,
      .acc  = acc,
    }};

    samples.push_back(smooth::calib::sample_sensor(s1, m1, spatial, std));
    samples.push_back(smooth::calib::sample_sensor(s2, m2, spatial, std));
  }

  std::vector<std::shared_ptr<smooth::calib::Sensor>> sensors{s1, s2};
  std::vector<std::shared_ptr<smooth::calib::Measurement>> measurements{m1, m2};

  smooth::calib::calibrate(sensors, measurements, samples);
}
