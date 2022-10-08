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

Rate::Rate(std::shared_ptr<const Gyro> sensor, double t_S, const Vec3d & y, const Mat3d & sqrt_inf)
    : Measurement(std::move(sensor), t_S, y, sqrt_inf)
{}

Eigen::VectorXd Rate::h(const EvalData & data) const { return gyro_h(data.kin.v_S, data.intr); }

std::optional<Eigen::MatrixXd> Rate::dh_dvS(const EvalData & data) const
{
  return std::get<1>(diff::dr<1, diff::Type::Autodiff>(gyro_h, wrt(data.kin.v_S, data.intr), std::index_sequence<0>{}));
}

std::optional<Eigen::MatrixXd> Rate::dh_dintr(const EvalData & data) const
{
  return std::get<1>(diff::dr<1, diff::Type::Autodiff>(gyro_h, wrt(data.kin.v_S, data.intr), std::index_sequence<1>{}));
}

std::vector<std::shared_ptr<Residual>> Rate::Config::create_residuals(
  const std::chrono::nanoseconds t0, const DataMap & datasets, const SensorMap & sensors) const
{
  auto sensor_obj          = std::dynamic_pointer_cast<const Gyro>(sensors.at(sensor));
  const auto & dataset_obj = std::get<TypedTimeSeries<Vec3d>>(datasets.at(dataset));

  const Eigen::Matrix3d sqrt_inf = stdev.cwiseInverse().cwiseSqrt().asDiagonal();

  std::vector<std::shared_ptr<Residual>> ret;

  for (const auto & sample : dataset_obj) {
    const double t_dbl = std::chrono::duration_cast<std::chrono::duration<double>>(sample.t_S - t0).count();
    ret.push_back(std::make_shared<Rate>(sensor_obj, t_dbl, sample.y, sqrt_inf));
  }

  return ret;
}

}  // namespace smooth::calib
