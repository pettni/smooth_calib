// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <chrono>
#include <string>
#include <unordered_map>

#include <ezconfig/yaml_fwd.hpp>

#include "dataset.hpp"

namespace smooth::calib {

class DataSource
{
public:
  /**
   * @brief Constructor.
   */
  DataSource();

  /**
   * @brief Destructor.
   */
  virtual ~DataSource();

  /**
   * @brief Read data from source.
   */
  virtual std::unordered_map<std::string, Dataset> read() const = 0;
};

/**
 * @brief Fit a pose spline to a SE3 timeseries.
 */
std::function<SE3d(double)> fit_spline(const TypedTimeSeries<SE3d> & data);

}  // namespace smooth::calib

EZ_YAML_DECLARE(smooth::calib::DataSource);
