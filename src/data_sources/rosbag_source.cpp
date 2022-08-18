// copyright (c) 2022 petter nilsson. mit license.

#include "smooth/calib/data_sources/rosbag_source.hpp"

#include <rmw/rmw.h>
#include <rosbag2_cpp/readers/sequential_reader.hpp>
#include <rosbag2_cpp/typesupport_helpers.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <rosidl_typesupport_cpp/identifier.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <spdlog/spdlog.h>

using namespace rosbag2_cpp;

namespace smooth::calib {

struct RosbagSource::Impl
{};

RosbagSource::RosbagSource(const Config & config)
    : m_config(config), m_impl(std::make_unique<Impl>())
{}

RosbagSource::~RosbagSource() = default;

std::vector<SensorData> RosbagSource::read() const
{
  rosbag2_storage::StorageOptions sopts{m_config.filename, "sqlite3"};
  ConverterOptions copts{"cdr", rmw_get_serialization_format()};
  readers::SequentialReader reader{};

  reader.open(sopts, copts);

  rosbag2_storage::StorageFilter filter;
  for (auto & topic_config : m_config.topics) { filter.topics.push_back(topic_config.topic_name); }
  reader.set_filter(filter);

  const auto & ti = rosidl_typesupport_cpp::typesupport_identifier;
  std::unordered_map<std::string, std::string> msgtype_map;
  std::unordered_map<std::string, std::shared_ptr<rcpputils::SharedLibrary>> lib_map;
  std::unordered_map<std::string, const rosidl_message_type_support_t *> ts_map;
  for (const auto & item : reader.get_all_topics_and_types()) {
    msgtype_map.emplace(item.name, item.type);
    lib_map.emplace(item.name, get_typesupport_library(item.type, "rosidl_typesupport_cpp"));
    ts_map.emplace(item.name, get_typesupport_handle(item.type, ti, lib_map[item.name]));
  }

  while (reader.has_next()) {
    const auto msg_serialized = reader.read_next();
    const auto msg_topic_name = msg_serialized->topic_name;
    const auto msg_topic_type = msgtype_map[msg_topic_name];

    if (msg_topic_type == "sensor_msgs/msg/PointCloud2") {
      auto msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
      auto ok  = rmw_deserialize(
        msg_serialized->serialized_data.get(), ts_map.at(msg_topic_name), msg.get());
      if (ok) {
        spdlog::info("Deserialized {} of type {}", msg_topic_name, msg_topic_type);
      } else {
        spdlog::warn("Failed to deserialize {} of type {}", msg_topic_name, msg_topic_type);
      }
    }

    if (msg_topic_type == "sensor_msgs/msg/Imu") {
      auto msg = std::make_unique<sensor_msgs::msg::Imu>();
      auto ok  = rmw_deserialize(
        msg_serialized->serialized_data.get(), ts_map.at(msg_topic_name), msg.get());
      if (ok) {
        spdlog::info("Deserialized {} of type {}", msg_topic_name, msg_topic_type);
      } else {
        spdlog::warn("Failed to deserialize {} of type {}", msg_topic_name, msg_topic_type);
      }
    }

    if (msg_topic_type == "sensor_msgs/msg/Image") {
      auto msg = std::make_unique<sensor_msgs::msg::Image>();
      auto ok  = rmw_deserialize(
        msg_serialized->serialized_data.get(), ts_map.at(msg_topic_name), msg.get());
      if (ok) {
        spdlog::info("Deserialized {} of type {}", msg_topic_name, msg_topic_type);
      } else {
        spdlog::warn("Failed to deserialize {} of type {}", msg_topic_name, msg_topic_type);
      }
    }

    if (msg_topic_type == "sensor_msgs/msg/MagneticField") {
      auto msg = std::make_unique<sensor_msgs::msg::MagneticField>();
      auto ok  = rmw_deserialize(
        msg_serialized->serialized_data.get(), ts_map.at(msg_topic_name), msg.get());
      if (ok) {
        spdlog::info("Deserialized {} of type {}", msg_topic_name, msg_topic_type);
      } else {
        spdlog::warn("Failed to deserialize {} of type {}", msg_topic_name, msg_topic_type);
      }
    }
  }

  return {};
}

}  // namespace smooth::calib
