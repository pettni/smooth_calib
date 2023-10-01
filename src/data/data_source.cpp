// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/data/data_source.hpp"

#include <ranges>

#include <smooth/spline/fit.hpp>

#include <ezconfig/yaml.hpp>

namespace smooth::calib {

DataSource::DataSource() = default;

DataSource::~DataSource() = default;

std::function<SE3d(double)> fit_spline(const TypedTimeSeries<SE3d> & data)
{
  const auto t_S0           = data[0].t_S;
  const auto time_transform = [&](const auto & sample) {
    return std::chrono::duration_cast<std::chrono::duration<double>>(sample.t_S - t_S0).count();
  };
  const auto pose_transform = [&](const auto & sample) { return sample.y; };
  auto ts                   = data | std::views::transform(time_transform);
  auto xs                   = data | std::views::transform(pose_transform);
  return fit_spline(ts, xs, spline_specs::FixedDerCubic<SE3d>{});
}

}  // namespace smooth::calib

EZ_YAML_DEFINE(smooth::calib::DataSource);
