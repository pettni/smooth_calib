// smooth_calib: Sensor Calibration for Mobile Robots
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

#include "smooth/calib/sensors/camera.hpp"

#include <smooth/compat/autodiff.hpp>

#include <smooth/diff.hpp>

namespace smooth::calib {

template<typename T>
Eigen::Vector2<T>
camera_h(const SE3<T> & P_WS, const Eigen::Vector3<T> & lm_W, const Eigen::VectorX<T> & intr)
{
  const Eigen::Vector3<T> lm_S = P_WS.inverse() * lm_W;

  const T xp = lm_S.x() / lm_S.z();
  const T yp = lm_S.y() / lm_S.z();

  const T fx = intr(0);
  const T fy = intr(1);
  const T cx = intr(2);
  const T cy = intr(3);

  const T d0 = intr(4);
  const T d1 = intr(5);
  const T d2 = intr(6);
  const T d3 = intr(7);
  const T d4 = intr(8);

  const T r2    = xp * xp + yp * yp;
  const T r4    = r2 * r2;
  const T ratio = 1. + d0 * r2 + d1 * r4 + d4 * (r2 * r4);
  const T xpp   = xp * ratio + 2 * d2 * xp * yp + d3 * (r2 + 2 * xp * xp);
  const T ypp   = yp * ratio + d2 * (r2 + 2 * yp * yp) + 2 * d3 * xp * yp;

  return Eigen::Vector2<T>{
    fx * xpp + cx,
    fy * ypp + cy,
  };
}

Camera::Camera(std::string name) : Sensor(std::move(name), 9) {}

CameraLandmarkMeasurement::CameraLandmarkMeasurement() : Measurement(3)
{
  var_meas_prior.setZero(3);
}

CameraLandmarkMeasurement::CameraLandmarkMeasurement(const Eigen::Vector3d & lm) : Measurement(3)
{
  var_meas_prior = lm;
}

int CameraLandmarkMeasurement::n_y() const { return 2; }

Eigen::VectorXd CameraLandmarkMeasurement::h(const EvalData & data) const
{
  const SE3d P_WS            = data.kin.P_WS;
  const Eigen::VectorXd intr = data.intr;
  const Eigen::Vector3d meas = data.meas;

  return camera_h(P_WS, meas, intr);
}

std::optional<Eigen::MatrixXd> CameraLandmarkMeasurement::dh_dPS(const EvalData & data) const
{
  const auto f_diff = [&]<typename T>(const SE3<T> & P_WS) -> Eigen::Vector2<T> {
    const Eigen::VectorX<T> intr = data.intr.template cast<T>();
    const Eigen::Vector3<T> lm   = data.meas.template cast<T>();

    return camera_h(P_WS, lm, intr);
  };

  const SE3d P_WS = data.kin.P_WS;
  return std::get<1>(diff::dr<1, diff::Type::Autodiff>(f_diff, wrt(P_WS)));
}

std::optional<Eigen::MatrixXd> CameraLandmarkMeasurement::dh_dintr(const EvalData & data) const
{
  const auto f_diff = [&]<typename T>(const Eigen::VectorX<T> & intr) -> Eigen::Vector2<T> {
    const SE3<T> P_WS          = data.kin.P_WS.template cast<T>();
    const Eigen::Vector3<T> lm = data.meas.template cast<T>();

    return camera_h(P_WS, lm, intr);
  };

  const Eigen::VectorXd intr = data.intr;
  return std::get<1>(diff::dr<1, diff::Type::Autodiff>(f_diff, wrt(intr)));
}

std::optional<Eigen::MatrixXd> CameraLandmarkMeasurement::dh_dmeas(const EvalData & data) const
{
  const auto f_diff = [&]<typename T>(const Eigen::Vector3<T> & lm) -> Eigen::Vector2<T> {
    const SE3<T> P_WS            = data.kin.P_WS.template cast<T>();
    const Eigen::VectorX<T> intr = data.intr.template cast<T>();

    return camera_h(P_WS, lm, intr);
  };

  const Eigen::Vector3d lm = data.meas;
  return std::get<1>(diff::dr<1, diff::Type::Autodiff>(f_diff, wrt(lm)));
}

}  // namespace smooth::calib
