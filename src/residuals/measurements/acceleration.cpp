// Copyright (C) 2022 Petter Nilsson. MIT License.

// clang-format off
#include <smooth/compat/autodiff.hpp>
// clang-format on

#include "smooth/calib/residuals/measurements/acceleration.hpp"

#include <smooth/diff.hpp>

namespace smooth::calib {

inline const auto accel_h = []<typename T>(
                              const SE3<T> & P_WS,
                              const Tangent<SE3<T>> & a_S,
                              const Eigen::VectorX<T> & intr,
                              const T & g) -> Eigen::Vector3<T> {
  const Eigen::Vector3<T> s  = Accelerometer::Scaling(intr);
  const Eigen::Vector3<T> b  = Accelerometer::Bias(intr);
  const Eigen::Matrix3<T> CS = Accelerometer::CrossSensitivityMatrix(intr);

  const Eigen::Vector3<T> g_W{T(0), T(0), g};

  return s.asDiagonal() * CS * (a_S.template head<3>() + P_WS.so3().inverse() * g_W + b);
};

Acceleration::Acceleration(
  std::shared_ptr<const Accelerometer> sensor, double t_S, const VecXd & y, const MatXd & sqrt_inf, double g)
    : Measurement(sensor, t_S, y, sqrt_inf), m_g(g)
{
  if (dynamic_cast<const Accelerometer *>(sensor.get()) == nullptr) {
    throw std::runtime_error("Acceleration not associated with an accelerometer");
  }
}

double Acceleration::g() const { return m_g; }

Eigen::VectorXd Acceleration::h(const EvalData & data) const
{
  return accel_h(data.kin.P_WS, data.kin.a_S, data.intr, m_g);
}

std::optional<Eigen::MatrixXd> Acceleration::dh_dPS(const EvalData & data) const
{
  return std::get<1>(diff::dr<1, diff::Type::Autodiff>(
    accel_h, wrt(data.kin.P_WS, data.kin.a_S, data.intr, m_g), std::index_sequence<0>{}));
}

std::optional<Eigen::MatrixXd> Acceleration::dh_daS(const EvalData & data) const
{
  return std::get<1>(diff::dr<1, diff::Type::Autodiff>(
    accel_h, wrt(data.kin.P_WS, data.kin.a_S, data.intr, m_g), std::index_sequence<1>{}));
}

std::optional<Eigen::MatrixXd> Acceleration::dh_dintr(const EvalData & data) const
{
  return std::get<1>(diff::dr<1, diff::Type::Autodiff>(
    accel_h, wrt(data.kin.P_WS, data.kin.a_S, data.intr, m_g), std::index_sequence<2>{}));
}

std::vector<std::shared_ptr<Residual>> Acceleration::Config::create_residuals(
  const std::chrono::nanoseconds t0, const DataMap & datasets, const SensorMap & sensors) const
{
  auto sensor_obj          = std::dynamic_pointer_cast<const Accelerometer>(sensors.at(sensor));
  const auto & dataset_obj = std::get<TypedTimeSeries<Vec3d>>(datasets.at(dataset));

  const Eigen::Vector3d sqrt_inf = stdev.cwiseInverse().cwiseSqrt();

  std::vector<std::shared_ptr<Residual>> ret;

  for (const auto & sample : dataset_obj) {
    const double t_dbl = std::chrono::duration_cast<std::chrono::duration<double>>(sample.t_S - t0).count();
    ret.push_back(std::make_shared<Acceleration>(sensor_obj, t_dbl, sample.y, sqrt_inf, g));
  }

  return ret;
}

}  // namespace smooth::calib
