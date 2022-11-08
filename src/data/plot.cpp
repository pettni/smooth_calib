// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/data/plot.hpp"

#include <ranges>

#include <fmt/chrono.h>
#include <fmt/format.h>
#include <matplotlib/matplotlibcpp.h>
#include <smooth/detail/utils.hpp>

namespace plt = matplotlibcpp;

template<class... Ts>
struct overloaded : Ts...
{
  using Ts::operator()...;
};

namespace smooth::calib {

void plot_timeseries(
  const std::vector<std::reference_wrapper<const Dataset>> & datasets, const std::vector<std::string_view> & labels)
{
  std::chrono::nanoseconds t0(std::numeric_limits<int64_t>::max());

  for (const auto & dataset_variant_ref : datasets) {
    std::visit(
      [&t0](const auto & dataset) {
        if (!dataset.empty()) { t0 = std::min(t0, dataset.front().t_S); }
      },
      dataset_variant_ref.get());
  }

  for (const auto & [dataset_variant_ref, label] : utils::zip(datasets, labels)) {
    std::visit(
      overloaded{
        [&](const auto & rn_dataset) {
          if (rn_dataset.empty()) { return; }
          std::vector<double> tt(rn_dataset.size()), xx(rn_dataset.size());

          for (auto i = 0u; const auto & sample : rn_dataset) {
            tt[i++] = std::chrono::duration_cast<std::chrono::duration<double>>(sample.t_S - t0).count();
          }

          for (auto n = 0u; n < rn_dataset.front().y.size(); ++n) {
            for (auto i = 0u; const auto & sample : rn_dataset) { xx[i++] = sample.y(n); }
            plt::named_plot(fmt::format("${}_{}$", label, n), tt, xx);
          }
        },
        [](const TypedTimeSeries<SE3d> &) { throw std::runtime_error("Not implemented"); },
        [](const std::vector<TypedSampleWithId<Vec2d>> &) { throw std::runtime_error("Not implemented"); },
      },
      dataset_variant_ref.get());
  }

  plt::xlabel(fmt::format("Time [s] with t0={:%S}s", t0));
  plt::ylabel("Data");
  plt::legend();
  plt::show();
}

}  // namespace smooth::calib
