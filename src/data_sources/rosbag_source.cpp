// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/data_sources/rosbag_source.hpp"

#include <rclcpp/time.hpp>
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
#include <std_msgs/msg/header.hpp>

#include "pcl_iterator.hpp"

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
  std::unordered_map<std::string, std::string> sensor_remaps;
  for (auto & topic_config : m_config.topics) {
    filter.topics.push_back(topic_config.topic_name);
    if (topic_config.sensor_name.has_value()) {
      sensor_remaps[topic_config.topic_name] = topic_config.sensor_name.value();
    }
  }
  reader.set_filter(filter);

  const auto & ti = rosidl_typesupport_cpp::typesupport_identifier;
  std::unordered_map<std::string, std::string> msgtype_map;
  std::unordered_map<std::string, std::shared_ptr<rcpputils::SharedLibrary>> lib_map;
  std::unordered_map<std::string, const rosidl_message_type_support_t *> ts_map;
  for (const auto & item : reader.get_all_topics_and_types()) {
    spdlog::info("Adding type info for {}", item.type);
    msgtype_map.emplace(item.name, item.type);
    lib_map.emplace(item.name, get_typesupport_library(item.type, "rosidl_typesupport_cpp"));
    ts_map.emplace(item.name, get_typesupport_handle(item.type, ti, lib_map[item.name]));
  }

  std::optional<std::chrono::nanoseconds> t_end{};
  std::unordered_map<std::string, SensorData> mapped_datasets;

  // helper function that adds a measurement into the right dataset
  const auto add_single_sample = [&mapped_datasets, &sensor_remaps]<typename SampleDataType>(
                                   const std::string & topic_name,
                                   const std_msgs::msg::Header & header,
                                   const SampleDataType & sample_data,
                                   const std::string & tag = "") {
    const std::string sensor =
      sensor_remaps.contains(topic_name) ? sensor_remaps[topic_name] : header.frame_id;
    const std::string dataset_id = fmt::format("{}_{}_{}", topic_name, sensor, tag);

    if (!mapped_datasets.contains(dataset_id)) {
      mapped_datasets.insert({
        dataset_id,
        SensorData{
          SingleSensorData{
            .sensor = sensor,
            .data   = TypedTimeSeries<SampleDataType>{},
          },
        },
      });
    }

    auto & dataset = std::get<SingleSensorData>(mapped_datasets.at(dataset_id));

    const TypedSample<SampleDataType> new_sample{
      .t_S = std::chrono::nanoseconds{rclcpp::Time(header.stamp).nanoseconds()},
      .y   = sample_data,
    };

    std::get<TypedTimeSeries<SampleDataType>>(dataset.data).push_back(new_sample);
  };

  while (reader.has_next()) {
    const auto msg_serialized = reader.read_next();
    std::chrono::nanoseconds time_stamp{rclcpp::Time(msg_serialized->time_stamp).nanoseconds()};

    if (m_config.t_beg.has_value() && time_stamp < m_config.t_beg.value()) {
      // before desired start
      continue;
    }

    if (!t_end.has_value() && m_config.t_len.has_value()) {
      // set desired end
      t_end = time_stamp + m_config.t_len.value();
    } else if (t_end.has_value() && time_stamp > t_end.value()) {
      // after desired end
      break;
    }

    const auto msg_topic_name = msg_serialized->topic_name;
    const auto msg_topic_type = msgtype_map[msg_topic_name];

    if (msg_topic_type == "sensor_msgs/msg/PointCloud2") {
      auto msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
      auto ok  = rmw_deserialize(
        msg_serialized->serialized_data.get(), ts_map.at(msg_topic_name), msg.get());
      if (ok == RMW_RET_OK) {
        for (PclIterator it(*msg); it; ++it) {
          Eigen::Vector3d y = (*it).cast<double>();
          add_single_sample(msg_topic_name, msg->header, y);
        }
      } else {
        spdlog::warn("Failed to deserialize {} of type {}", msg_topic_name, msg_topic_type);
      }
    }

    if (msg_topic_type == "sensor_msgs/msg/Imu") {
      auto msg = std::make_unique<sensor_msgs::msg::Imu>();
      auto ok  = rmw_deserialize(
        msg_serialized->serialized_data.get(), ts_map.at(msg_topic_name), msg.get());
      if (ok == RMW_RET_OK) {
        spdlog::info("Deserialized {} of type {}", msg_topic_name, msg_topic_type);
        spdlog::info("Message:\n{}", sensor_msgs::msg::to_yaml(*msg));
        Eigen::Vector3d acceleration{
          msg->linear_acceleration.x,
          msg->linear_acceleration.y,
          msg->linear_acceleration.z,
        };
        Eigen::Vector3d rate{
          msg->angular_velocity.x,
          msg->angular_velocity.y,
          msg->angular_velocity.z,
        };
        add_single_sample(msg_topic_name, msg->header, acceleration, "acc");
        add_single_sample(msg_topic_name, msg->header, rate, "rate");
      } else {
        spdlog::warn("Failed to deserialize {} of type {}", msg_topic_name, msg_topic_type);
      }
    }

    if (msg_topic_type == "sensor_msgs/msg/Image") {
      auto msg = std::make_unique<sensor_msgs::msg::Image>();
      auto ok  = rmw_deserialize(
        msg_serialized->serialized_data.get(), ts_map.at(msg_topic_name), msg.get());
      if (ok == RMW_RET_OK) {
        spdlog::info("Deserialized {} of type {}", msg_topic_name, msg_topic_type);
      } else {
        spdlog::warn("Failed to deserialize {} of type {}", msg_topic_name, msg_topic_type);
      }
    }

    if (msg_topic_type == "sensor_msgs/msg/MagneticField") {
      auto msg = std::make_unique<sensor_msgs::msg::MagneticField>();
      auto ok  = rmw_deserialize(
        msg_serialized->serialized_data.get(), ts_map.at(msg_topic_name), msg.get());
      if (ok == RMW_RET_OK) {
        spdlog::info("Deserialized {} of type {}", msg_topic_name, msg_topic_type);
        spdlog::info("Message:\n{}", sensor_msgs::msg::to_yaml(*msg));
      } else {
        spdlog::warn("Failed to deserialize {} of type {}", msg_topic_name, msg_topic_type);
      }
    }
  }

  std::vector<SensorData> ret;
  for (auto & [id, dataset] : mapped_datasets) { ret.push_back(std::move(dataset)); }
  return ret;
}

}  // namespace smooth::calib
