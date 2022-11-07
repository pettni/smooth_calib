// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/data/plot.hpp"

#include <ranges>

#include <fmt/format.h>
#include <matplotlib/matplotlibcpp.h>

namespace plt = matplotlibcpp;

namespace smooth::calib {

void plot_timeseries(const TypedTimeSeries<Vec3d> & dataset, const std::string & title)
{
  auto t0 = dataset.front().t_S;

  std::vector<double> tt(dataset.size());
  std::vector<double> xx(dataset.size());

  for (auto i = 0u; const auto & x : dataset) {
    tt[i++] = std::chrono::duration_cast<std::chrono::duration<double>>(x.t_S - t0).count();
  }

  for (auto n = 0u; n < 3; ++n) {
    for (auto i = 0u; const auto & x : dataset) { xx[i++] = x.y(n); }
    plt::named_plot(fmt::format("$x_{}$", n), tt, xx);
  }
  plt::title(title);
  plt::xlabel("Time [s]");
  plt::ylabel("Data");
  plt::legend();

  plt::show();
}

}  // namespace smooth::calib
