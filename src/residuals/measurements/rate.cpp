// Copyright (C) 2022 Petter Nilsson. MIT License.

// clang-format off
#include <smooth/compat/autodiff.hpp>
// clang-format on

#include "smooth/calib/residuals/measurements/rate.hpp"

#include <smooth/diff.hpp>

namespace smooth::calib {

const inline auto gyro_h =
  []<typename T>(const Tangent<SE3<T>> & v_S, const Eigen::VectorX<T> & intr) -> Eigen::Vector3<T> {
  assert(intr.size() == 12);

  const Eigen::Vector3<T> s  = Gyro::Scaling(intr);
  const Eigen::Vector3<T> b  = Gyro::Bias(intr);
  const Eigen::Matrix3<T> CS = Gyro::CrossSensitivityMatrix(intr);

  return s.asDiagonal() * CS * (v_S.template tail<3>() + b);
};

Rate::Rate(std::shared_ptr<const Gyro> sensor, double t_S, const VecXd & y, const MatXd & sqrt_inf)
    : Measurement(sensor, t_S, y, sqrt_inf)
{}

Eigen::VectorXd Rate::h(const EvalData & data) const { return gyro_h(data.kin.v_S, data.intr); }

std::optional<Eigen::MatrixXd> Rate::dh_dvS(const EvalData & data) const
{
  return std::get<1>(diff::dr<1, diff::Type::Autodiff>(
    gyro_h, wrt(data.kin.v_S, data.intr), std::index_sequence<0>{}));
}

std::optional<Eigen::MatrixXd> Rate::dh_dintr(const EvalData & data) const
{
  return std::get<1>(diff::dr<1, diff::Type::Autodiff>(
    gyro_h, wrt(data.kin.v_S, data.intr), std::index_sequence<1>{}));
}

}  // namespace smooth::calib
