// Copyright (C) 2022 Petter Nilsson. MIT License.

// clang-format off
#include <smooth/compat/autodiff.hpp>
// clang-format on

#include "smooth/calib/residuals/measurements/magnetic_field.hpp"

#include <smooth/diff.hpp>

namespace smooth::calib {

const inline auto magnetometer_h =
  []<typename T>(const SE3<T> & P_WS, const Eigen::VectorX<T> & intr) -> Eigen::Vector3<T> {
  using std::cos, std::sin;

  assert(intr.size() == 1);

  const T & delta = Magnetometer::InclinationAngle(intr);       // inclination angle
  const Eigen::Vector3<T> field_W{0., cos(delta), sin(delta)};  // ENU frame

  return P_WS.so3().inverse() * field_W;
};

MagneticField::MagneticField(
  std::shared_ptr<const Magnetometer> sensor, double t_S, const Vec3d & y, const Mat3d & sqrt_inf)
    : Measurement(std::move(sensor), t_S, y, sqrt_inf)
{}

Eigen::VectorXd MagneticField::h(const EvalData & data) const { return magnetometer_h(data.kin.P_WS, data.intr); }

std::optional<Eigen::MatrixXd> MagneticField::dh_dPS(const EvalData & data) const
{
  return std::get<1>(
    diff::dr<1, diff::Type::Autodiff>(magnetometer_h, wrt(data.kin.P_WS, data.intr), std::index_sequence<0>{}));
}

std::optional<Eigen::MatrixXd> MagneticField::dh_dintr(const EvalData & data) const
{
  return std::get<1>(
    diff::dr<1, diff::Type::Autodiff>(magnetometer_h, wrt(data.kin.P_WS, data.intr), std::index_sequence<1>{}));
}

std::vector<std::shared_ptr<Residual>> MagneticField::Config::create_residuals(
  const std::chrono::nanoseconds t0, const DataMap & datasets, const SensorMap & sensors) const
{
  auto sensor_obj          = std::dynamic_pointer_cast<const Magnetometer>(sensors.at(sensor));
  const auto & dataset_obj = std::get<TypedTimeSeries<Vec3d>>(datasets.at(dataset));

  const Eigen::Matrix3d sqrt_inf = stdev.cwiseInverse().cwiseSqrt().asDiagonal();

  std::vector<std::shared_ptr<Residual>> ret;

  for (const auto & sample : dataset_obj) {
    const double t_dbl = std::chrono::duration_cast<std::chrono::duration<double>>(sample.t_S - t0).count();
    ret.push_back(std::make_shared<MagneticField>(sensor_obj, t_dbl, sample.y, sqrt_inf));
  }

  return ret;
}

}  // namespace smooth::calib
