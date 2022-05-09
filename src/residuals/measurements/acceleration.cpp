// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/residuals/measurements/acceleration.hpp"

#include <smooth/compat/autodiff.hpp>

#include <smooth/diff.hpp>

namespace smooth::calib {

template<typename T>
Eigen::Vector3<T> accel_h(
  const SE3<T> & P_WS, const Tangent<SE3<T>> & a_S, const Eigen::VectorX<T> & intr, const T & g)
{
  const Eigen::Vector3<T> s  = Accelerometer::Scaling(intr);
  const Eigen::Vector3<T> b  = Accelerometer::Bias(intr);
  const Eigen::Matrix3<T> CS = Accelerometer::CrossSensitivityMatrix(intr);

  const Eigen::Vector3<T> g_W{T(0), T(0), g};

  return s.asDiagonal() * CS * (a_S.template head<3>() + P_WS.so3().inverse() * g_W + b);
}

Acceleration::Acceleration(
  std::shared_ptr<const Accelerometer> sensor,
  double t_S,
  const VecXd & y,
  const MatXd & sqrt_inf,
  double g)
    : Measurement(sensor, t_S, y, sqrt_inf), m_g(g)
{
  if (dynamic_cast<const Accelerometer *>(sensor.get()) == nullptr) {
    throw std::runtime_error("Acceleration not associated with an accelerometer");
  }
}

double Acceleration::g() const { return m_g; }

Eigen::VectorXd Acceleration::h(const EvalData & data) const
{
  const SE3d P_WS            = data.kin.P_WS;
  const Tangent<SE3d> a_S    = data.kin.a_S;
  const Eigen::VectorXd intr = data.intr;
  const double g             = m_g;

  return accel_h(P_WS, a_S, intr, g);
}

std::optional<Eigen::MatrixXd> Acceleration::dh_dPS(const EvalData & data) const
{
  const auto f_diff = [&]<typename T>(const SE3<T> & P_WS) -> Eigen::Vector3<T> {
    const Tangent<SE3<T>> a_S    = data.kin.a_S.template cast<T>();
    const Eigen::VectorX<T> intr = data.intr.template cast<T>();
    const T g                    = static_cast<T>(m_g);

    return accel_h(P_WS, a_S, intr, g);
  };

  const SE3d P_WS = data.kin.P_WS;
  return std::get<1>(diff::dr<1, diff::Type::Autodiff>(f_diff, wrt(P_WS)));
}

std::optional<Eigen::MatrixXd> Acceleration::dh_daS(const EvalData & data) const
{
  const auto f_diff = [&]<typename T>(const Eigen::Vector<T, 6> & a_S) -> Eigen::Vector3<T> {
    const SE3<T> P_WS            = data.kin.P_WS.template cast<T>();
    const Eigen::VectorX<T> intr = data.intr.template cast<T>();
    const T g                    = static_cast<T>(m_g);

    return accel_h(P_WS, a_S, intr, g);
  };

  const Tangent<SE3d> a_S = data.kin.a_S;
  return std::get<1>(diff::dr<1, diff::Type::Autodiff>(f_diff, wrt(a_S)));
}

std::optional<Eigen::MatrixXd> Acceleration::dh_dintr(const EvalData & data) const
{
  const auto f_diff = [&]<typename T>(const Eigen::VectorX<T> & intr) -> Eigen::Vector3<T> {
    const SE3<T> P_WS         = data.kin.P_WS.template cast<T>();
    const Tangent<SE3<T>> a_S = data.kin.a_S.template cast<T>();
    const T g                 = static_cast<T>(m_g);

    return accel_h(P_WS, a_S, intr, g);
  };

  const Eigen::VectorXd intr = data.intr;
  return std::get<1>(diff::dr<1, diff::Type::Autodiff>(f_diff, wrt(intr)));
}

}  // namespace smooth::calib
