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

#include "smooth/calib/sensors/accelerometer.hpp"

namespace smooth::calib {

Accelerometer::Accelerometer(double g) : Sensor(12) {}

AccelerometerSample::AccelerometerSample(
  std::shared_ptr<const Accelerometer> sensor, double time, const Eigen::Vector3d & accel)
    : Sample(sensor, {time}), m_accel(accel)
{}

int AccelerometerSample::n_res() const { return 3; }

Eigen::VectorXd AccelerometerSample::evaluate(const SampleVars & vars)
{
  const Eigen::Vector3d a_lin = vars.movement[0].acc.head<3>();

  const Eigen::Matrix3d S  = scaling(vars.intrinsics).asDiagonal();
  const Eigen::Matrix3d CS = cross_sensitivity(vars.intrinsics);
  const Eigen::Vector3d b  = bias(vars.intrinsics);

  return S * CS * (a_lin + b);
}

std::optional<Eigen::MatrixXd> AccelerometerSample::dh_daS(const SampleVars & vars, int n) const
{
  assert(n == 0);

  const Eigen::Matrix3d S  = scaling(vars.intrinsics).asDiagonal();
  const Eigen::Matrix3d CS = cross_sensitivity(vars.intrinsics);

  Eigen::MatrixXd ret(3, 6);
  ret.leftCols(3) = S * CS;
  ret.rightCols(3).setZero();
  return ret;
}

Eigen::Vector3d AccelerometerSample::scaling(const Eigen::VectorXd & intrinsics)
{
  return Eigen::Vector3d::Ones() + intrinsics.segment<3>(0);
}

Eigen::Vector3d AccelerometerSample::bias(const Eigen::VectorXd & intrinsics)
{
  return intrinsics.segment<3>(3);
}

Eigen::Matrix3d AccelerometerSample::cross_sensitivity(const Eigen::VectorXd & intrinsics)
{
  return Eigen::Matrix3d{
    {1., intrinsics(6), intrinsics(7)},
    {intrinsics(8), 1., intrinsics(9)},
    {intrinsics(10), intrinsics(11), 1.},
  };
}

}  // namespace smooth::calib
