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

Accelerometer::Accelerometer(std::string name, double g) : Sensor(std::move(name), 12), m_g(g) {}

double Accelerometer::g() const { return m_g; }

AccelerometerSample::AccelerometerSample(
  std::shared_ptr<const Accelerometer> sensor, double time, const Eigen::Vector3d & accel)
    : Sample(sensor, {time}), m_accel(accel)
{}

int AccelerometerSample::n_res() const { return 3; }

Eigen::VectorXd AccelerometerSample::h(const SampleVars & vars) const
{
  const smooth::SO3d R_WS     = vars[0].pose.so3();
  const Eigen::Vector3d a_lin = vars[0].acc.head<3>();

  const Eigen::Vector3d g_W{0, 0, std::dynamic_pointer_cast<const Accelerometer>(m_sensor)->g()};

  const Eigen::Matrix3d S  = scaling().asDiagonal();
  const Eigen::Matrix3d CS = cross_sensitivity();
  const Eigen::Vector3d b  = bias();

  return S * CS * (a_lin + R_WS.inverse() * g_W + b);
}

Eigen::MatrixXd AccelerometerSample::sqrt_inf() const { return Eigen::MatrixXd::Identity(3, 3); }

std::optional<Eigen::MatrixXd> AccelerometerSample::dh_daS(const SampleVars & vars, int n) const
{
  assert(n == 0);

  const Eigen::Matrix3d S  = scaling().asDiagonal();
  const Eigen::Matrix3d CS = cross_sensitivity();

  Eigen::MatrixXd ret(3, 6);
  ret.leftCols(3) = S * CS;
  ret.rightCols(3).setZero();
  return ret;
}

Eigen::Vector3d AccelerometerSample::scaling() const
{
  return Eigen::Vector3d::Ones() + m_sensor->var_intr.segment<3>(0);
}

Eigen::Vector3d AccelerometerSample::bias() const { return m_sensor->var_intr.segment<3>(3); }

Eigen::Matrix3d AccelerometerSample::cross_sensitivity() const
{
  const auto & intr = m_sensor->var_intr;
  return Eigen::Matrix3d{
    {1., intr(6), intr(7)},
    {intr(8), 1., intr(9)},
    {intr(10), intr(11), 1.},
  };
}

}  // namespace smooth::calib
