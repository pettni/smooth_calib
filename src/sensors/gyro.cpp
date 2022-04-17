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

#include "smooth/calib/sensors/gyro.hpp"

namespace smooth::calib {

Gyro::Gyro() : Sensor() {}

Eigen::VectorXd Gyro::h(
  const smooth::SE3d &, const Eigen::Vector<double, 6> & v, const Eigen::Vector<double, 6> &) const
{
  // scaling
  Eigen::Vector3d s = m_intrinsics.segment<3>(0);

  // bias
  Eigen::Vector3d b = m_intrinsics.segment<3>(3);

  // cross sensitivity
  Eigen::Matrix3d CS{
    {1., m_intrinsics(6), m_intrinsics(7)},
    {m_intrinsics(8), 1, m_intrinsics(9)},
    {m_intrinsics(10), m_intrinsics(11), 1},
  };

  return s.asDiagonal() * CS * (v.tail<3>() + b);
}

}  // namespace smooth::calib
