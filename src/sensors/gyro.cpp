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

#include <smooth/compat/autodiff.hpp>

#include <smooth/diff.hpp>

namespace smooth::calib {

template<typename T>
Eigen::Vector3<T> gyro_h(const Tangent<SE3<T>> & v_S, const Eigen::VectorX<T> & intr)
{
  assert(intr.size() >= 12);

  const Eigen::Vector3<T> s = Eigen::Vector3<T>::Ones() + intr.template segment<3>(0);
  const Eigen::Vector3<T> b = intr.template segment<3>(3);
  const Eigen::Matrix3<T> CS{
    {T(1.), intr(6), intr(7)},
    {intr(8), T(1.), intr(9)},
    {intr(10), intr(11), T(1.)},
  };

  return s.asDiagonal() * CS * (v_S.template tail<3>() + b);
}

Gyro::Gyro(std::string name) : Sensor(std::move(name), 12) {}

GyroMeasurement::GyroMeasurement() {}

int GyroMeasurement::n_res() const { return 3; }

Eigen::VectorXd GyroMeasurement::h(const Sensor & sensor, const std::vector<Spatial> & vars) const
{
  return gyro_h(vars[0].vel, sensor.var_intr);
}

std::optional<Eigen::MatrixXd>
GyroMeasurement::dh_dvS(const Sensor & sensor, const std::vector<Spatial> & vars, int n) const
{
  assert(n == 0);

  const auto f_diff = [&]<typename T>(const Eigen::Vector<T, 6> & v_S) -> Eigen::Vector3<T> {
    const Eigen::VectorX<T> intr = sensor.var_intr.template cast<T>();
    return gyro_h(v_S, intr);
  };

  const Tangent<SE3d> v_S = vars[0].vel;
  return std::get<1>(diff::dr<1, diff::Type::Autodiff>(f_diff, wrt(v_S)));
}

std::optional<Eigen::MatrixXd>
GyroMeasurement::dh_dintr(const Sensor & sensor, const std::vector<Spatial> & vars) const
{
  const auto f_diff = [&]<typename T>(const Eigen::VectorX<T> & intr) -> Eigen::Vector3<T> {
    const Tangent<SE3<T>> v_S = vars[0].vel.template cast<T>();
    return gyro_h(v_S, intr);
  };

  const Eigen::VectorXd intr = sensor.var_intr;
  return std::get<1>(diff::dr<1, diff::Type::Autodiff>(f_diff, wrt(intr)));
}

}  // namespace smooth::calib
