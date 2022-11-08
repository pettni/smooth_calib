// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "dataset.hpp"

namespace smooth::calib {

/**
 * @brief Plot multiple Rn-like timeseries in the same plot.
 */
void plot_timeseries(
  const std::vector<std::reference_wrapper<const Dataset>> & datasets, const std::vector<std::string_view> & labels);

}  // namespace smooth::calib
