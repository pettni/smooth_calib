// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <concepts>
#include <filesystem>
#include <optional>

#include "data_source.hpp"

namespace smooth::calib {

// clang-format off
template<typename T>
concept RosbagExtractor =
requires {
  typename T::MsgType;
} &&
requires(const T & t, const typename T::MsgType & msg)
{
  /// Extracted data type
  {t.type()} -> std::convertible_to<SensorData::Type>;
  /// Frame extraction function
  {t.frame(msg)} -> std::convertible_to<std::string>;
  /// Data extraction function
  {t(msg)} -> std::convertible_to<TimeSeries>;
};
// clang-format on

/**
 * @brief Rosbag data source.
 */
class RosbagSource : public DataSource
{
public:
  /**
   * @brief Configuration.
   */
  struct Config
  {
    /// @brief Rosbag filename.
    std::filesystem::path filename{};

    /**
     * @brief Timeseries to extract.
     *
     * The sensor name is taken from the topic name.
     */
    struct TimeSeries
    {
      /// @brief Topic name.
      std::string topic_name{};
      /// @brief Identifier of extractor.
      std::string extractor{};
      /// @brief Sensor name that is assigned to time series.
      std::string sensor{};
      /// @brief Filter on message frame name.
      std::optional<std::string> frame{};
    };

    /// @brief Topics to read.
    std::vector<TimeSeries> timeseries{};
    /// @brief Read start time (measured from first time in bag). If unset, read from beginning.
    std::optional<std::chrono::milliseconds> t_beg{};
    /// @brief Length of time to read (measured from t_beg). If unset, read until end.
    std::optional<std::chrono::milliseconds> t_len{};

    /// @brief Create default Config.
    static Config Default() { return Config{}; }
  };

  /**
   * @brief Constructor.
   */
  RosbagSource(const Config & config = Config::Default());

  /**
   * @brief Destructor.
   */
  ~RosbagSource();

  /**
   * @brief Add extractor type.
   *
   * @param name extractor identifier
   * @param extractor
   *
   * @note Must include "detail/rosbag_source_impl.hpp" for implementation.
   */
  template<RosbagExtractor Extractor>
  void add_extractor(const std::string & name, Extractor && extractor);

  /**
   * @brief Read data.
   */
  std::vector<SensorData> read() const override;

private:
  Config m_config;

  struct Impl;
  std::unique_ptr<Impl> m_impl;
};

}  // namespace smooth::calib
