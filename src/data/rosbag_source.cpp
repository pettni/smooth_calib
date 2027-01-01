// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/data/rosbag_source.hpp"

#include <boost/hana/adapt_struct.hpp>
#include <ezconfig/yaml.hpp>
#include <ezconfig/yaml_types/hana.hpp>
#include <ezconfig/yaml_types/smooth.hpp>
#include <ezconfig/yaml_types/stl.hpp>
#include <rclcpp/typesupport_helpers.hpp>
#include <rclcpp/version.h>
#include <rmw/rmw.h>
#include <rosbag2_cpp/readers/sequential_reader.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <rosidl_typesupport_cpp/identifier.hpp>
#include <smooth/compat/ros.hpp>
#include <spdlog/spdlog.h>

#include "smooth/calib/data/rosbag_topic_readers.hpp"

using namespace rosbag2_cpp;

namespace smooth::calib {

/// @brief Instantiate static members
std::unordered_map<std::string, std::unique_ptr<WrappedTopicReaderBase>> RosbagSource::s_readers{};

void WrappedTopicReaderBase::set_msg(
  const rcutils_uint8_array_s & msg_s, const rosidl_message_type_support_t * typesupp)
{
  if (rmw_deserialize(&msg_s, typesupp, msg_ptr()) != RMW_RET_OK) {
    throw std::runtime_error("Deserialization failed");
  }
}

RosbagSource::RosbagSource(const Config & config) : m_config{config} {}

RosbagSource::~RosbagSource() = default;

void RosbagSource::AddDefaultReaders()
{
  static bool called{false};
  if (!called) {
    AddReader("imu_rate", ImuReaderRate{});
    AddReader("imu_accel", ImuReaderLinearAcceleration{});
    AddReader("magnetic_field", MagneticFieldReader{});
    AddReader("pcl", Pointcloud2Reader{});
    AddReader("odom", OdometryReaderPose{});
  }
  called = true;
}

std::unordered_map<std::string, Dataset> RosbagSource::read() const
{
  // check that readers are available
  for (const auto & ts : m_config.datasets) {
    if (!s_readers.contains(ts.reader)) { throw std::runtime_error(fmt::format("Reader {} not available", ts.reader)); }
  }

  rosbag2_storage::StorageOptions sopts{m_config.filename, "sqlite3"};
  ConverterOptions copts{"cdr", rmw_get_serialization_format()};
  readers::SequentialReader reader{};

  reader.open(sopts, copts);

  std::unordered_map<std::string, std::string> topic2type;
  for (const auto & metadata : reader.get_all_topics_and_types()) { topic2type[metadata.name] = metadata.type; }

  const auto & ti = rosidl_typesupport_cpp::typesupport_identifier;
  rosbag2_storage::StorageFilter filter;
  std::unordered_map<std::string, std::shared_ptr<rcpputils::SharedLibrary>> lib_map;
  std::unordered_map<std::string, const rosidl_message_type_support_t *> typesupp_map;

  spdlog::info("Generating type support");
  for (const auto & data : m_config.datasets) {
    const auto topic = data.topic;
    if (lib_map.contains(topic)) { continue; }
    if (!topic2type.contains(topic)) { throw std::runtime_error(fmt::format("Topic {} not in bag", topic)); }
    spdlog::info(" -{}: adding {} type support", data.topic, topic2type[data.topic]);
    const auto & type  = topic2type.at(topic);
    const auto library = rclcpp::get_typesupport_library(type, ti);
#if RCLCPP_VERSION_MAJOR == 16  // Humble
    typesupp_map.emplace(topic, rclcpp::get_typesupport_handle(type, ti, *library));
#else
    typesupp_map.emplace(topic, rclcpp::get_message_typesupport_handle(type, ti, *library));
#endif
    lib_map.emplace(topic, library);
    filter.topics.push_back(topic);
  }
  reader.set_filter(filter);

  std::optional<std::chrono::nanoseconds> t_start{};  // smallest timestamp in bag to read [absolute time]
  std::optional<std::chrono::nanoseconds> t_end{};    // largest timestamp in bag to read [absolute time]
  std::unordered_map<std::string, Dataset> datasets{};

  while (reader.has_next()) {
    const auto msg_s = reader.read_next();
#if RCLCPP_VERSION_MAJOR == 16  // Humble
    const std::chrono::nanoseconds time_stamp{msg_s->time_stamp};
#else
    const std::chrono::nanoseconds time_stamp{msg_s->recv_timestamp};
#endif

    if (!t_start.has_value()) {
      t_start = time_stamp;
      if (m_config.t_beg.has_value()) { t_start.value() += m_config.t_beg.value(); }

      t_end = std::chrono::nanoseconds{std::numeric_limits<int64_t>::max()};
      if (m_config.t_len.has_value()) { t_end.value() = t_start.value() + m_config.t_len.value(); }
    }

    if (time_stamp < t_start.value()) {
      continue;  // before desired start
    }

    if (time_stamp > t_end.value()) {
      break;  // after desired end
    }

    const auto msg_topic      = msg_s->topic_name;
    const auto msg_topic_type = topic2type[msg_topic];
    const auto & typesupp     = typesupp_map.at(msg_topic);

    // for all extractors associated with topic
    for (const auto & ts : m_config.datasets) {
      if (ts.topic == msg_topic) {
        const auto & extractor = s_readers.at(ts.reader);
        extractor->set_msg(*msg_s->serialized_data, typesupp);
        if (!ts.frame.has_value() || ts.frame.value() == extractor->frame()) {
          auto msg_data = extractor->extract();
          if (!datasets.contains(ts.name)) {
            datasets[ts.name] = std::move(msg_data);
          } else {
            // append to existing
            auto visitor = [&](auto & x) {
              const auto & msg_data_ = std::get<std::decay_t<decltype(x)>>(msg_data);
              std::move(msg_data_.begin(), msg_data_.end(), std::back_inserter(x));
            };
            std::visit(visitor, datasets[ts.name]);
          }
        }
      }
    }
  }

  spdlog::info("Results:");
  for (const auto & [name, dataset] : datasets) {
    spdlog::info(
      " -{}: {} samples of type {}",
      name,
      std::visit([](const auto & x) { return x.size(); }, dataset),
      dataset.index());
  }

  return datasets;
}

}  // namespace smooth::calib

BOOST_HANA_ADAPT_STRUCT(smooth::calib::RosbagSource::Config::Dataset, name, topic, frame, reader);

BOOST_HANA_ADAPT_STRUCT(smooth::calib::RosbagSource::Config, filename, datasets, t_beg, t_len);

EZ_YAML_REGISTER(
  smooth::calib::DataSource, "!rosbag", smooth::calib::RosbagSource, smooth::calib::RosbagSource::Config);
