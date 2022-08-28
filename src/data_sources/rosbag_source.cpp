// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/data_sources/rosbag_source.hpp"

#include <nav_msgs/msg/odometry.hpp>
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
#include <smooth/compat/ros.hpp>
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

Eigen::Vector3d from_ros(const geometry_msgs::msg::Point & x) { return {x.x, x.y, x.z}; }

Eigen::Vector3d from_ros(const geometry_msgs::msg::Vector3 & x) { return {x.x, x.y, x.z}; }

std::chrono::nanoseconds from_ros(const builtin_interfaces::msg::Time & x)
{
  return std::chrono::nanoseconds{rclcpp::Time(x).nanoseconds()};
}

template<typename SampleDataType>
void add_single_sample(
  std::unordered_map<std::string, SensorData> & datasets,
  const SensorData::Type & type,
  const std::string & sensor,
  const TypedSample<SampleDataType> & sample)
{
  const std::string dataset_id = fmt::format("{}_{}", sensor, static_cast<int>(type));

  if (!datasets.contains(dataset_id)) {
    datasets.insert({
      dataset_id,
      SensorData{.type = type, .sensor = sensor, .data = TypedTimeSeries<SampleDataType>{}},
    });
  }

  std::get<TypedTimeSeries<SampleDataType>>(datasets.at(dataset_id).data).push_back(sample);
}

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
    spdlog::info("Adding type info for {}", item.type);
    msgtype_map.emplace(item.name, item.type);
    lib_map.emplace(item.name, get_typesupport_library(item.type, "rosidl_typesupport_cpp"));
    ts_map.emplace(item.name, get_typesupport_handle(item.type, ti, lib_map[item.name]));
  }

  std::optional<std::chrono::nanoseconds> t_end{};
  std::unordered_map<std::string, SensorData> data_map;

  while (reader.has_next()) {
    const auto msg_s = reader.read_next();
    std::chrono::nanoseconds time_stamp{rclcpp::Time(msg_s->time_stamp).nanoseconds()};

    if (m_config.t_beg.has_value() && time_stamp < m_config.t_beg.value()) {
      continue;  // before desired start
    }

    if (!t_end.has_value() && m_config.t_len.has_value()) {
      t_end = time_stamp + m_config.t_len.value();  // set desired end
    } else if (t_end.has_value() && time_stamp > t_end.value()) {
      break;  // after desired end
    }

    const auto msg_topic_name = msg_s->topic_name;
    const auto msg_topic_type = msgtype_map[msg_topic_name];

    if (msg_topic_type == "sensor_msgs/msg/PointCloud2") {
      sensor_msgs::msg::PointCloud2 msg;
      auto ok = rmw_deserialize(msg_s->serialized_data.get(), ts_map.at(msg_topic_name), &msg);
      if (ok == RMW_RET_OK) {
        const auto t_S = from_ros(msg.header.stamp);
        for (PointCloud2Iterator it{msg}; it; ++it) {
          TypedSample<Vec3d> sample{.t_S = t_S, .y = (*it).cast<double>()};
          add_single_sample(data_map, SensorData::Type::POINT3D, msg.header.frame_id, sample);
        }
      } else {
        spdlog::warn("Failed to deserialize {} of type {}", msg_topic_name, msg_topic_type);
      }
    }

    if (msg_topic_type == "sensor_msgs/msg/Imu") {
      sensor_msgs::msg::Imu msg;
      auto ok = rmw_deserialize(msg_s->serialized_data.get(), ts_map.at(msg_topic_name), &msg);
      if (ok == RMW_RET_OK) {
        TypedSample<Vec3d> rate_s{
          .t_S = from_ros(msg.header.stamp),
          .y   = from_ros(msg.angular_velocity),
        };
        add_single_sample(
          data_map, SensorData::Type::ANGULAR_VELOCITY, msg.header.frame_id, rate_s);
        TypedSample<Vec3d> acc_s{
          .t_S = from_ros(msg.header.stamp),
          .y   = from_ros(msg.linear_acceleration),
        };
        add_single_sample(
          data_map, SensorData::Type::LINEAR_ACCELERATION, msg.header.frame_id, acc_s);
      } else {
        spdlog::warn("Failed to deserialize {} of type {}", msg_topic_name, msg_topic_type);
      }
    }

    if (msg_topic_type == "nav_msgs/msg/Odometry") {
      nav_msgs::msg::Odometry msg;
      auto ok = rmw_deserialize(msg_s->serialized_data.get(), ts_map.at(msg_topic_name), &msg);
      if (ok == RMW_RET_OK) {
        TypedSample<SE3d> sample{
          .t_S = from_ros(msg.header.stamp),
          .y   = Map<geometry_msgs::msg::Pose>(msg.pose.pose),
        };
        add_single_sample(data_map, SensorData::Type::POSE3D, msg.header.frame_id, sample);
      }
    }

    if (msg_topic_type == "sensor_msgs/msg/Image") {
      sensor_msgs::msg::Image msg;
      auto ok = rmw_deserialize(msg_s->serialized_data.get(), ts_map.at(msg_topic_name), &msg);
      if (ok == RMW_RET_OK) {
      } else {
        spdlog::warn("Failed to deserialize {} of type {}", msg_topic_name, msg_topic_type);
      }
    }

    if (msg_topic_type == "sensor_msgs/msg/MagneticField") {
      sensor_msgs::msg::MagneticField msg;
      auto ok = rmw_deserialize(msg_s->serialized_data.get(), ts_map.at(msg_topic_name), &msg);
      if (ok == RMW_RET_OK) {
        TypedSample<Vec3d> sample{
          .t_S = from_ros(msg.header.stamp),
          .y   = from_ros(msg.magnetic_field),
        };
        add_single_sample(data_map, SensorData::Type::MAGNETIC_FIELD, msg.header.frame_id, sample);
      } else {
        spdlog::warn("Failed to deserialize {} of type {}", msg_topic_name, msg_topic_type);
      }
    }
  }

  std::vector<SensorData> ret;
  for (auto & [id, dataset] : data_map) { ret.push_back(std::move(dataset)); }
  return ret;
}

}  // namespace smooth::calib
