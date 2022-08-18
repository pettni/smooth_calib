// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <filesystem>
#include <optional>

#include "data_source.hpp"

namespace smooth::calib {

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

    struct Topic
    {
      /// @brief Topic name
      std::string topic_name{};
      /// @brief Topic type
      std::string topic_type{};
      /// @brief Sensor name. If unset, topic frame name is used to identify sensor.
      std::optional<std::string> sensor_name{};
    };

    /// @brief Topics to read.
    std::vector<Topic> topics{};
    /// @brief Time to start reading (measured from first time in bag). If unset, read from
    /// beginning.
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

  std::vector<SensorData> read() const override;

private:
  Config m_config;

  struct Impl;
  std::unique_ptr<Impl> m_impl;
};

}  // namespace smooth::calib
