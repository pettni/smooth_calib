// Copyright (C) 2027 Petter Nilsson. MIT License.

#pragma once

#include "residual.hpp"

namespace smooth::calib {

/// Signed distance from a point in frame Q to a plane in frame R, divided by sigma.
/// Both poses map into the same world frame. A constant reference pose gives a fixed map.
/// The correspondence and plane parameters stay fixed during evaluation.
class PointToPlaneResidual final : public Residual
{
public:
  /// The normal is normalized internally. Point coordinates and sigma are in meters.
  PointToPlaneResidual(
    std::shared_ptr<const Expr<SE3d>> P_WQ,
    const Vec3d & point_Q,
    std::shared_ptr<const Expr<SE3d>> P_WR,
    const Vec3d & center_R,
    const Vec3d & normal_R,
    double sigma);

  Eigen::Index dof() const override { return 1; }

protected:
  void
  eval_impl(VecXd & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das) const override;

private:
  std::shared_ptr<const Expr<SE3d>> m_P_WQ, m_P_WR;
  Vec3d m_point_Q, m_center_R, m_weighted_normal_R;
};

}  // namespace smooth::calib
