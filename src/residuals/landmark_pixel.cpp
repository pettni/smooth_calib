// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/residuals/landmark_pixel.hpp"

#include <smooth/compat/autodiff.hpp>
#include <smooth/diff.hpp>

namespace smooth::calib {

inline const auto camera_h = []<typename T>(
                               const SE3<T> & P_WS,
                               const Eigen::Vector3<T> & lm_W,
                               const Eigen::Vector4<T> & cm,
                               const Eigen::Vector<T, 5> & dist) -> Eigen::Vector2<T> {
  const Eigen::Vector3<T> lm_S = P_WS.inverse() * lm_W;

  const T xp = lm_S.x() / lm_S.z();
  const T yp = lm_S.y() / lm_S.z();

  const T & fx = cm(0);
  const T & fy = cm(1);
  const T & cx = cm(2);
  const T & cy = cm(3);

  const T r2    = xp * xp + yp * yp;
  const T r4    = r2 * r2;
  const T ratio = 1. + dist(0) * r2 + dist(1) * r4 + dist(4) * (r2 * r4);
  const T xpp   = xp * ratio + 2 * dist(2) * xp * yp + dist(3) * (r2 + 2 * xp * xp);
  const T ypp   = yp * ratio + dist(2) * (r2 + 2 * yp * yp) + 2 * dist(3) * xp * yp;

  return Eigen::Vector2<T>{
    fx * xpp + cx,
    fy * ypp + cy,
  };
};

LandmarkPixelResidual::LandmarkPixelResidual(
  const std::shared_ptr<const Camera> & sensor,
  std::shared_ptr<const Expr<Vec3d>> lm_W,
  double t_S,
  const Vec2d & y,
  const Mat2d & sqrt_inf)
    : m_y(y), m_sqrt_inf(sqrt_inf), m_lm_W(lm_W), m_sensor(sensor)
{
  m_P_WS = sensor->P_WS(t_S);

  register_static_dep(m_P_WS.get());
  register_static_dep(m_lm_W.get());
  register_static_dep(m_sensor->camera_matrix_.get());
  register_static_dep(m_sensor->distortion_.get());
}

Eigen::Index LandmarkPixelResidual::dof() const { return 2; }

void LandmarkPixelResidual::eval_impl(
  Eigen::VectorXd & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das) const
{
  const auto * P_WS_ptr = m_P_WS.get();
  const auto * lm_W_ptr = m_lm_W.get();
  const auto * cm_ptr   = m_sensor->camera_matrix_.get();
  const auto * dist_ptr = m_sensor->distortion_.get();

  const auto & P_WS = std::any_cast<SE3d>(ys.at(P_WS_ptr));
  const auto & lm_W = std::any_cast<Vec3d>(ys.at(lm_W_ptr));
  const auto & cm   = std::any_cast<Vec4d>(ys.at(cm_ptr));
  const auto & dist = std::any_cast<Vec5d>(ys.at(dist_ptr));

  if (!dx_das.has_value()) {
    x = m_sqrt_inf * (camera_h(P_WS, lm_W, cm, dist) - m_y);
  } else {
    assert(dys_das.has_value());

    auto [x_loc, dx_dys_loc] = diff::dr<1, diff::Type::Autodiff>(camera_h, wrt(P_WS, lm_W, cm, dist));

    x = m_sqrt_inf * (x_loc - m_y);

    dx_dys_loc.applyOnTheLeft(m_sqrt_inf);

    dx_das.value().get().set_zero();
    dys_das.value().get().add_with_chain_rule(dx_das.value().get(), P_WS_ptr, dx_dys_loc.middleCols<6>(0));
    dys_das.value().get().add_with_chain_rule(dx_das.value().get(), lm_W_ptr, dx_dys_loc.middleCols<3>(6));
    dys_das.value().get().add_with_chain_rule(dx_das.value().get(), cm_ptr, dx_dys_loc.middleCols<4>(9));
    dys_das.value().get().add_with_chain_rule(dx_das.value().get(), dist_ptr, dx_dys_loc.middleCols<5>(13));
  }
}

}  // namespace smooth::calib
