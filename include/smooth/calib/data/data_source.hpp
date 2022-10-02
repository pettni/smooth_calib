// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <chrono>
#include <variant>
#include <vector>

#include <Eigen/Core>
#include <smooth/se3.hpp>

#include "../industrial_park.hpp"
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
struct TypedSampleWithId
{
  /// @brief Time when sample was collected.
  std::chrono::nanoseconds t_S;
  /// @brief Sample identity
  int64_t id;
  /// @brief Measurement value [SI units].
  SampleDataType y;
};

template<typename SampleDataType>
using TypedTimeSeries = std::vector<TypedSample<SampleDataType>>;

// clang-format off
using Dataset = std::variant<
  TypedTimeSeries<Vec2d>,
  TypedTimeSeries<Vec3d>,
  TypedTimeSeries<Vec6d>,
  TypedTimeSeries<VecXd>,
  TypedTimeSeries<SE3d>,
  std::vector<TypedSampleWithId<Vec2d>>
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
  virtual std::unordered_map<std::string, Dataset> read() const = 0;
};

struct DataSourceConfig : public YamlIndustrialPark<DataSourceConfig>
{
  virtual ~DataSourceConfig()                                    = default;
  virtual std::shared_ptr<DataSource> create_data_source() const = 0;
};

}  // namespace smooth::calib
