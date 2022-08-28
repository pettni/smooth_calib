// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <chrono>
#include <variant>
#include <vector>

#include <Eigen/Core>
#include <smooth/se3.hpp>

#include "../types.hpp"

namespace smooth::calib {

template<typename SampleDataType>
struct TypedSample
{
  /// @brief Time when sample was collected.
  std::chrono::nanoseconds t_S;
  /// @brief Measurement value [SI units].
  SampleDataType y;
};

template<typename SampleDataType>
using TypedTimeSeries = std::vector<TypedSample<SampleDataType>>;

// clang-format off
using TimeSeries = std::variant<
  TypedTimeSeries<Vec2d>,
  TypedTimeSeries<Vec3d>,
  TypedTimeSeries<SE3d>
>;
// clang-format on

struct SensorData
{
  /// @brief Data type
  enum class Type {
    ANGULAR_VELOCITY,
    IMAGE,
    LINEAR_ACCELERATION,
    LINEAR_VELOCITY,
    MAGNETIC_FIELD,
    PIXEL,
    POINT3D,
    POSE3D,
  } type{};

  /// @brief Name of sensor that collected the data.
  std::string sensor{};

  /// @brief Data collected by sensor.
  TimeSeries data{};
};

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
