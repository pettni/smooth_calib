// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/residuals/measurements/rate.hpp"

#include <smooth/compat/autodiff.hpp>

#include <smooth/diff.hpp>

namespace smooth::calib {

template<typename T>
Eigen::Vector3<T> gyro_h(const Tangent<SE3<T>> & v_S, const Eigen::VectorX<T> & intr)
{
  assert(intr.size() == 12);

  const Eigen::Vector3<T> s  = Gyro::Scaling(intr);
  const Eigen::Vector3<T> b  = Gyro::Bias(intr);
  const Eigen::Matrix3<T> CS = Gyro::CrossSensitivityMatrix(intr);

  return s.asDiagonal() * CS * (v_S.template tail<3>() + b);
}

Rate::Rate(std::shared_ptr<const Gyro> sensor, double t_S, const VecXd & y, const MatXd & sqrt_inf)
    : Measurement(sensor, t_S, y, sqrt_inf)
{}

Eigen::VectorXd Rate::h(const EvalData & data) const { return gyro_h(data.kin.v_S, data.intr); }

std::optional<Eigen::MatrixXd> Rate::dh_dvS(const EvalData & data) const
{
  const auto f_diff = [&]<typename T>(const Eigen::Vector<T, 6> & v_S) -> Eigen::Vector3<T> {
    const Eigen::VectorX<T> intr = data.intr.template cast<T>();
    return gyro_h(v_S, intr);
  };

  const Tangent<SE3d> v_S = data.kin.v_S;
  return std::get<1>(diff::dr<1, diff::Type::Autodiff>(f_diff, wrt(v_S)));
}

std::optional<Eigen::MatrixXd> Rate::dh_dintr(const EvalData & data) const
{
  const auto f_diff = [&]<typename T>(const Eigen::VectorX<T> & intr) -> Eigen::Vector3<T> {
    const Tangent<SE3<T>> v_S = data.kin.v_S.template cast<T>();
    return gyro_h(v_S, intr);
  };

  const Eigen::VectorXd intr = data.intr;
  return std::get<1>(diff::dr<1, diff::Type::Autodiff>(f_diff, wrt(intr)));
}

}  // namespace smooth::calib
