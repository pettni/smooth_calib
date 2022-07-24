// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/residuals/measurements/landmark_pixel.hpp"

#include <smooth/compat/autodiff.hpp>

#include <smooth/diff.hpp>

namespace smooth::calib {

inline const auto camera_h = []<typename T>(
                               const SE3<T> & P_WS,
                               const Eigen::Vector3<T> & lm_W,
                               const Eigen::VectorX<T> & intr) -> Eigen::Vector2<T> {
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
};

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
  const Eigen::Vector3d extra = data.extra;
  return camera_h(data.kin.P_WS, extra, data.intr);
}

std::optional<Eigen::MatrixXd> LandMarkPixel::dh_dPS(const EvalData & data) const
{
  const Eigen::Vector3d extra = data.extra;
  return std::get<1>(diff::dr<1, diff::Type::Autodiff>(
    camera_h, wrt(data.kin.P_WS, extra, data.intr), std::index_sequence<0>{}));
}

std::optional<Eigen::MatrixXd> LandMarkPixel::dh_dintr(const EvalData & data) const
{
  const Eigen::Vector3d extra = data.extra;
  return std::get<1>(diff::dr<1, diff::Type::Autodiff>(
    camera_h, wrt(data.kin.P_WS, extra, data.intr), std::index_sequence<2>{}));
}

std::optional<Eigen::MatrixXd> LandMarkPixel::dh_dextra(const EvalData & data) const
{
  const Eigen::Vector3d extra = data.extra;
  return std::get<1>(diff::dr<1, diff::Type::Autodiff>(
    camera_h, wrt(data.kin.P_WS, extra, data.intr), std::index_sequence<1>{}));
}

}  // namespace smooth::calib
