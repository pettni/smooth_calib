// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <chrono>
#include <variant>
#include <vector>

#include <Eigen/Core>

namespace smooth::calib {

template<std::size_t N>
struct RnSample
{
  /// @brief Time when sample was collected.
  std::chrono::nanoseconds t_S;
  /// @brief Measurement value [SI units].
  Eigen::Vector<double, N> y;
};

// clang-format off
using Sample = std::variant<
  RnSample<2>,
  RnSample<3>
>;
// clang-format on

struct SingleSensorData
{
  /// @brief Name of sensor that collected the data.
  std::string sensor{};
  /// @brief Data collected by sensor.
  std::vector<Sample> data{};
};

// clang-format off
using SensorData = std::variant<
  SingleSensorData
>;
// clang-format on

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
  virtual std::vector<SensorData> read() const = 0;
};

}  // namespace smooth::calib
