// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <concepts>
#include <filesystem>
#include <memory>
#include <optional>

#include "data_source.hpp"

namespace smooth::calib {

// clang-format off
template<typename T>
concept RosbagTopicReader =
requires {
  typename T::MsgType;
} &&
requires(const T & t, const typename T::MsgType & msg)
{
  /// Frame extraction function
  {t.frame(msg)} -> std::convertible_to<std::string>;
  /// Data extraction function
  {t(msg)} -> std::convertible_to<Dataset>;
};
// clang-format on

// forward-declaration
class WrappedTopicReaderBase;

/**
 * @brief Rosbag data source.
 */
class RosbagSource : public DataSource
{
public:
  /**
   * @brief Configuration.
   */
  struct Config : public DataSource::Config
  {
    struct Dataset
    {
      /// @brief Dataset name.
      std::string name;
      /// @brief Topic name to read.
      std::string topic{};
      /// @brief Filter on message frame name.
      std::optional<std::string> frame{};
      /// @brief Identifier of reader.
      std::string reader{};
    };

    /// @brief Rosbag filename.
    std::filesystem::path filename{};

    /// @brief Datasets to read.
    std::vector<Dataset> datasets{};
    /// @brief Read start time (measured from first time in bag). If unset, read from beginning.
    std::optional<std::chrono::milliseconds> t_beg{};
    /// @brief Length of time to read (measured from t_beg). If unset, read until end.
    std::optional<std::chrono::milliseconds> t_len{};

    /// @brief Create default Config.
    static Config Default() { return Config{}; }

    /// @brief Create datasource from config
    std::shared_ptr<DataSource> create_data_source() const override;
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
   * @brief Add topic reader.
   *
   * @param name reader tag
   * @param reader
   */
  template<RosbagTopicReader Reader>
  static void AddReader(const std::string & tag, Reader && extractor);

  /**
   * @brief Add default readers.
   */
  static void AddDefaultReaders();

  /**
   * @brief Read data.
   */
  std::unordered_map<std::string, Dataset> read() const override;

private:
  Config m_config;

  static std::unordered_map<std::string, std::unique_ptr<WrappedTopicReaderBase>> s_readers;
};

}  // namespace smooth::calib

#include "detail/rosbag_source_impl.hpp"
