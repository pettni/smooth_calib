// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/residuals/measurements/landmark_pixel.hpp"

#include <smooth/compat/autodiff.hpp>

#include <smooth/diff.hpp>

#include <iostream>

namespace smooth::calib {

template<typename T>
Eigen::Vector2<T>
camera_h(const SE3<T> & P_WS, const Eigen::Vector3<T> & lm_W, const Eigen::VectorX<T> & intr)
{
  const Eigen::Vector3<T> lm_S = P_WS.inverse() * lm_W;

  const T xp = lm_S.x() / lm_S.z();
  const T yp = lm_S.y() / lm_S.z();

  const T & fx = Camera::Fx(intr);
  const T & fy = Camera::Fy(intr);
  const T & cx = Camera::Cx(intr);
  const T & cy = Camera::Cy(intr);
  const auto D = Camera::Distortion(intr);

  const T r2    = xp * xp + yp * yp;
  const T r4    = r2 * r2;
  const T ratio = 1. + D(0) * r2 + D(1) * r4 + D(4) * (r2 * r4);
  const T xpp   = xp * ratio + 2 * D(2) * xp * yp + D(3) * (r2 + 2 * xp * xp);
  const T ypp   = yp * ratio + D(2) * (r2 + 2 * yp * yp) + 2 * D(3) * xp * yp;

  return Eigen::Vector2<T>{
    fx * xpp + cx,
    fy * ypp + cy,
  };
}

LandMarkPixel::LandMarkPixel(
  std::shared_ptr<const Camera> sensor,
  std::shared_ptr<Var<VecXd>> lm,
  double t_S,
  const VecXd & y,
  const MatXd & sqrt_inf)
    : Measurement(sensor, t_S, y, sqrt_inf, std::move(lm))
{
  if (extravar()->dof() != 3) {
    throw std::runtime_error("LandMarkPixel: Landmark variable must be a 3-vector");
  }
}

Eigen::VectorXd LandMarkPixel::h(const EvalData & data) const
{
  const SE3d P_WS             = data.kin.P_WS;
  const Eigen::Vector3d extra = data.extra;

  return camera_h(P_WS, extra, data.intr);
}

std::optional<Eigen::MatrixXd> LandMarkPixel::dh_dPS(const EvalData & data) const
{
  const auto f_diff = [&]<typename T>(const SE3<T> & P_WS) -> Eigen::Vector2<T> {
    const Eigen::VectorX<T> intr = data.intr.template cast<T>();
    const Eigen::Vector3<T> lm   = data.extra.template cast<T>();

    return camera_h(P_WS, lm, intr);
  };

  const SE3d P_WS = data.kin.P_WS;
  return std::get<1>(diff::dr<1, diff::Type::Autodiff>(f_diff, wrt(P_WS)));
}

std::optional<Eigen::MatrixXd> LandMarkPixel::dh_dintr(const EvalData & data) const
{
  const auto f_diff = [&]<typename T>(const Eigen::VectorX<T> & intr) -> Eigen::Vector2<T> {
    const SE3<T> P_WS          = data.kin.P_WS.template cast<T>();
    const Eigen::Vector3<T> lm = data.extra.template cast<T>();

    return camera_h(P_WS, lm, intr);
  };

  const Eigen::VectorXd intr = data.intr;
  return std::get<1>(diff::dr<1, diff::Type::Autodiff>(f_diff, wrt(intr)));
}

std::optional<Eigen::MatrixXd> LandMarkPixel::dh_dextra(const EvalData & data) const
{
  const auto f_diff = [&]<typename T>(const Eigen::Vector3<T> & lm) -> Eigen::Vector2<T> {
    const SE3<T> P_WS            = data.kin.P_WS.template cast<T>();
    const Eigen::VectorX<T> intr = data.intr.template cast<T>();

    return camera_h(P_WS, lm, intr);
  };

  const Eigen::Vector3d lm = data.extra;
  return std::get<1>(diff::dr<1, diff::Type::Autodiff>(f_diff, wrt(lm)));
}

}  // namespace smooth::calib
