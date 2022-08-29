// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/data/rosbag_source.hpp"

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

inline Eigen::Vector3d from_ros(const geometry_msgs::msg::Vector3 & x) { return {x.x, x.y, x.z}; }

inline std::chrono::nanoseconds from_ros(const builtin_interfaces::msg::Time & x)
{
  return std::chrono::nanoseconds{rclcpp::Time(x).nanoseconds()};
}

void WrappedExtractorBase::set_msg(const rcutils_uint8_array_s & msg_s, const rosidl_message_type_support_t * typesupp)
{

  if (rmw_deserialize(&msg_s, typesupp, msg_ptr()) != RMW_RET_OK) {
    throw std::runtime_error("Deserialization failed");
  }
}

struct imu_rate_extractor
{
  using MsgType = sensor_msgs::msg::Imu;
  inline std::string frame(const MsgType & msg) const { return msg.header.frame_id; }
  inline Dataset operator()(const MsgType & msg) const
  {
    return TypedTimeSeries<Vec3d>{{.t_S = from_ros(msg.header.stamp), .y = from_ros(msg.angular_velocity)}};
  }
};

struct imu_linacc_extractor
{
  using MsgType = sensor_msgs::msg::Imu;
  inline std::string frame(const MsgType & msg) const { return msg.header.frame_id; }
  inline Dataset operator()(const MsgType & msg) const
  {
    return TypedTimeSeries<Vec3d>{{.t_S = from_ros(msg.header.stamp), .y = from_ros(msg.linear_acceleration)}};
  }
};

struct pcl_extractor
{
  using MsgType = sensor_msgs::msg::PointCloud2;
  inline std::string frame(const MsgType & msg) const { return msg.header.frame_id; }
  inline Dataset operator()(const MsgType & msg) const
  {
    const auto t_S = from_ros(msg.header.stamp);
    TypedTimeSeries<Vec3d> ret{};
    for (PointCloud2Iterator it{msg}; it; ++it) {
      ret.push_back(TypedSample<Vec3d>{.t_S = t_S, .y = (*it).cast<double>()});
    }
    return ret;
  }
};

struct odom_extractor
{
  using MsgType = nav_msgs::msg::Odometry;
  inline std::string frame(const MsgType & msg) const { return msg.child_frame_id; }
  inline Dataset operator()(const MsgType & msg) const
  {
    return TypedTimeSeries<SE3d>{
      {.t_S = from_ros(msg.header.stamp), .y = Map<const geometry_msgs::msg::Pose>(msg.pose.pose)}};
  }
};

RosbagSource::RosbagSource(const Config & config) : m_config{config}, m_extractors{}
{
  add_extractor("imu_rate", imu_rate_extractor{});
  add_extractor("imu_accel", imu_linacc_extractor{});
  add_extractor("pcl", pcl_extractor{});
  add_extractor("odom", odom_extractor{});
}

RosbagSource::~RosbagSource() = default;

std::unordered_map<std::string, Dataset> RosbagSource::read() const
{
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
    lib_map.emplace(topic, get_typesupport_library(topic2type[topic], "rosidl_typesupport_cpp"));
    typesupp_map.emplace(topic, get_typesupport_handle(topic2type[topic], ti, lib_map[topic]));
    filter.topics.push_back(topic);
  }
  reader.set_filter(filter);

  std::optional<std::chrono::nanoseconds> t_end{};
  std::unordered_map<std::string, Dataset> datasets{};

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

    const auto msg_topic      = msg_s->topic_name;
    const auto msg_topic_type = topic2type[msg_topic];
    const auto & typesupp     = typesupp_map.at(msg_topic);

    // for all extractors associated with topic
    for (const auto & ts : m_config.datasets) {
      if (ts.topic == msg_topic) {
        const auto & extractor = m_extractors.at(ts.extractor);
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
