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

#include <smooth/compat/autodiff.hpp>

#include <smooth/diff.hpp>

namespace smooth::calib {

template<typename T>
Eigen::Vector3<T> accel_h(
  const SE3<T> & P_WS, const Tangent<SE3<T>> & a_S, const Eigen::VectorX<T> & intr, const T & g)
{
  assert(intr.size() >= 12);

  const Eigen::Vector3<T> s = Eigen::Vector3<T>::Ones() + intr.template segment<3>(0);
  const Eigen::Vector3<T> b = intr.template segment<3>(3);
  const Eigen::Matrix3<T> CS{
    {T(1.), intr(6), intr(7)},
    {intr(8), T(1.), intr(9)},
    {intr(10), intr(11), T(1.)},
  };

  const Eigen::Vector3<T> g_W{T(0), T(0), g};

  return s.asDiagonal() * CS * (a_S.template head<3>() + P_WS.so3().inverse() * g_W + b);
}

Accelerometer::Accelerometer(std::string name, double g) : Sensor(std::move(name), 12), m_g(g) {}

double Accelerometer::g() const { return m_g; }

AccelerometerSample::AccelerometerSample(
  std::shared_ptr<const Accelerometer> sensor, double t_S, const Eigen::Vector3d & alin_S)
    : Sample(sensor, {t_S}), m_alin_S(alin_S)
{}

int AccelerometerSample::n_res() const { return 3; }

Eigen::VectorXd AccelerometerSample::h(const SampleVars & vars) const
{

  const SE3d P_WS            = vars[0].pose;
  const Tangent<SE3d> a_S    = vars[0].acc;
  const Eigen::VectorXd intr = sensor()->var_intr;
  const double g             = std::dynamic_pointer_cast<const Accelerometer>(m_sensor)->g();

  return accel_h(P_WS, a_S, intr, g);
}

Eigen::MatrixXd AccelerometerSample::sqrt_inf() const { return Eigen::MatrixXd::Identity(3, 3); }

std::optional<Eigen::MatrixXd> AccelerometerSample::dh_dPS(const SampleVars & vars, int n) const
{
  assert(n == 0);

  const auto f_diff = [&]<typename T>(const SE3<T> & P_WS) -> Eigen::Vector3<T> {
    const Tangent<SE3<T>> a_S    = vars[0].acc.template cast<T>();
    const Eigen::VectorX<T> intr = sensor()->var_intr.template cast<T>();
    const T g = static_cast<T>(std::dynamic_pointer_cast<const Accelerometer>(m_sensor)->g());

    return accel_h(P_WS, a_S, intr, g);
  };

  const SE3d P_WS = vars[0].pose;
  return std::get<1>(diff::dr<1, diff::Type::Autodiff>(f_diff, wrt(P_WS)));
}

std::optional<Eigen::MatrixXd> AccelerometerSample::dh_daS(const SampleVars & vars, int n) const
{
  assert(n == 0);

  const auto f_diff = [&]<typename T>(const Eigen::Vector<T, 6> & a_S) -> Eigen::Vector3<T> {
    const SE3<T> P_WS            = vars[0].pose.template cast<T>();
    const Eigen::VectorX<T> intr = sensor()->var_intr.template cast<T>();
    const T g = static_cast<T>(std::dynamic_pointer_cast<const Accelerometer>(m_sensor)->g());

    return accel_h(P_WS, a_S, intr, g);
  };

  const Tangent<SE3d> a_S = vars[0].acc;
  return std::get<1>(diff::dr<1, diff::Type::Autodiff>(f_diff, wrt(a_S)));
}

std::optional<Eigen::MatrixXd> AccelerometerSample::dh_dintr(const SampleVars & vars) const
{
  const auto f_diff = [&]<typename T>(const Eigen::VectorX<T> & intr) -> Eigen::Vector3<T> {
    const SE3<T> P_WS         = vars[0].pose.template cast<T>();
    const Tangent<SE3<T>> a_S = vars[0].acc.template cast<T>();
    const T g = static_cast<T>(std::dynamic_pointer_cast<const Accelerometer>(m_sensor)->g());

    return accel_h(P_WS, a_S, intr, g);
  };

  const Eigen::VectorXd intr = sensor()->var_intr;
  return std::get<1>(diff::dr<1, diff::Type::Autodiff>(f_diff, wrt(intr)));
}

}  // namespace smooth::calib
