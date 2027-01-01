// Copyright (C) 2027 Petter Nilsson. MIT License.

#include "smooth/calib/residuals/point_to_plane.hpp"

#include <cmath>
#include <stdexcept>

namespace smooth::calib {

PointToPlaneResidual::PointToPlaneResidual(
  std::shared_ptr<const Expr<SE3d>> P_WQ,
  const Vec3d & point_Q,
  std::shared_ptr<const Expr<SE3d>> P_WR,
  const Vec3d & center_R,
  const Vec3d & normal_R,
  double sigma)
    : m_P_WQ(std::move(P_WQ)), m_P_WR(std::move(P_WR)), m_point_Q(point_Q), m_center_R(center_R)
{
  if (!m_P_WQ || !m_P_WR || !point_Q.allFinite() || !center_R.allFinite()) {
    throw std::invalid_argument("Point-to-plane correspondence requires two poses and finite points");
  }
  const double length = normal_R.stableNorm();
  if (!std::isfinite(length) || length <= 0 || !std::isfinite(sigma) || sigma <= 0) {
    throw std::invalid_argument("Expected a finite nonzero normal and finite positive sigma");
  }
  m_weighted_normal_R = (normal_R / length) / sigma;
  register_static_dep(m_P_WQ);
  if (m_P_WR != m_P_WQ) { register_static_dep(m_P_WR); }
}

void PointToPlaneResidual::eval_impl(
  VecXd & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das) const
{
  const auto & P_WQ   = ys.at(m_P_WQ.get()).get<SE3d>();
  const auto & P_WR   = ys.at(m_P_WR.get()).get<SE3d>();
  const SE3d P_RQ     = P_WR.inverse() * P_WQ;
  const Vec3d point_R = P_RQ * m_point_Q;
  x.resize(1);
  x(0) = m_weighted_normal_R.dot(point_R - m_center_R);
  if (!dx_das) { return; }

  auto & der = dx_das->get();
  der.set_zero();
  dys_das->get().add_with_chain_rule(der, m_P_WQ.get(), m_weighted_normal_R.transpose() * P_RQ.dr_action(m_point_Q));
  // A right perturbation of the reference pose acts inversely on the transformed point.
  dys_das->get().add_with_chain_rule(
    der, m_P_WR.get(), -m_weighted_normal_R.transpose() * SE3d::Identity().dr_action(point_R));
}

}  // namespace smooth::calib
