#pragma once

#include <random>

#include "smooth/calib/measurement.hpp"
#include "smooth/calib/sensor.hpp"

namespace smooth::calib {

inline Sample sample_sensor(
  const std::shared_ptr<const Sensor> & sens,
  const std::shared_ptr<const Measurement> & meas,
  const EvalData & data,
  const Eigen::VectorXd & std)
{
  if (std.size() != meas->n_y()) { throw std::invalid_argument("sample_sensor: std wrong size"); }

  static std::mt19937 gen{std::random_device{}()};
  static std::normal_distribution<> dist;

  const Eigen::VectorXd noise =
    std.asDiagonal() * Eigen::VectorXd(meas->n_y()).unaryExpr([&](auto) { return dist(gen); });

  return Sample{
    .sensor      = sens,
    .measurement = meas,
    .t_S         = data.kin.t_S,
    .y           = meas->h(data) + noise,
    .sqrt_inv    = std.cwiseMax(1e-10).cwiseInverse().asDiagonal(),
  };
}

}  // namespace smooth::calib
