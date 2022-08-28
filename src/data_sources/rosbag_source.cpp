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
#include "smooth/calib/data_sources/detail/rosbag_source_impl.hpp"
#include "smooth/calib/ext/magic_enum/magic_enum.hpp"

using namespace rosbag2_cpp;

namespace smooth::calib {

inline Eigen::Vector3d from_ros(const geometry_msgs::msg::Vector3 & x) { return {x.x, x.y, x.z}; }

inline std::chrono::nanoseconds from_ros(const builtin_interfaces::msg::Time & x)
{
  return std::chrono::nanoseconds{rclcpp::Time(x).nanoseconds()};
}

struct imu_rate_extractor
{
  using MsgType = sensor_msgs::msg::Imu;
  inline SensorData::Type type() const { return SensorData::Type::ANGULAR_VELOCITY; }
  inline std::string frame(const MsgType & msg) const { return msg.header.frame_id; }
  inline TimeSeries operator()(const MsgType & msg) const
  {
    return TypedTimeSeries<Vec3d>{{.t_S = from_ros(msg.header.stamp), .y = from_ros(msg.angular_velocity)}};
  }
};

struct imu_linacc_extractor
{
  using MsgType = sensor_msgs::msg::Imu;
  inline SensorData::Type type() const { return SensorData::Type::LINEAR_ACCELERATION; }
  inline std::string frame(const MsgType & msg) const { return msg.header.frame_id; }
  inline TimeSeries operator()(const MsgType & msg) const
  {
    return TypedTimeSeries<Vec3d>{{.t_S = from_ros(msg.header.stamp), .y = from_ros(msg.linear_acceleration)}};
  }
};

struct pcl_extractor
{
  using MsgType = sensor_msgs::msg::PointCloud2;
  inline SensorData::Type type() const { return SensorData::Type::POINT3D; }
  inline std::string frame(const MsgType & msg) const { return msg.header.frame_id; }
  inline TimeSeries operator()(const MsgType & msg) const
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
  inline SensorData::Type type() const { return SensorData::Type::POSE3D; }
  inline std::string frame(const MsgType & msg) const { return msg.child_frame_id; }
  inline TimeSeries operator()(const MsgType & msg) const
  {
    return TypedTimeSeries<SE3d>{
      {.t_S = from_ros(msg.header.stamp), .y = Map<const geometry_msgs::msg::Pose>(msg.pose.pose)}};
  }
};

RosbagSource::RosbagSource(const Config & config) : m_config(config), m_impl(std::make_unique<Impl>())
{
  add_extractor("imu_rate", imu_rate_extractor{});
  add_extractor("imu_accel", imu_linacc_extractor{});
  add_extractor("pcl", pcl_extractor{});
  add_extractor("odom", odom_extractor{});
}

RosbagSource::~RosbagSource() = default;

std::vector<SensorData> RosbagSource::read() const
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
  for (const auto & data : m_config.timeseries) {
    const auto name = data.topic_name;
    if (lib_map.contains(name)) { continue; }
    if (!topic2type.contains(name)) { throw std::runtime_error(fmt::format("Topic {} not in bag", name)); }
    spdlog::info(" -{}: adding {} type support", data.topic_name, topic2type[data.topic_name]);
    lib_map.emplace(name, get_typesupport_library(topic2type[name], "rosidl_typesupport_cpp"));
    typesupp_map.emplace(name, get_typesupport_handle(topic2type[name], ti, lib_map[name]));
    filter.topics.push_back(name);
  }
  reader.set_filter(filter);

  std::optional<std::chrono::nanoseconds> t_end{};
  std::vector<SensorData> datasets(m_config.timeseries.size());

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
    for (auto i = 0u; i < m_config.timeseries.size(); ++i) {
      const auto & ts = m_config.timeseries[i];
      if (ts.topic_name == msg_topic) {
        const auto & extractor = m_impl->extractors.at(ts.extractor);
        extractor->set_msg(*msg_s->serialized_data, typesupp);
        if (!ts.frame.has_value() || ts.frame.value() == extractor->frame()) {
          auto timeseries = extractor->extract();
          if (std::visit([](const auto & x) { return x.empty(); }, datasets[i].data)) {
            // first
            datasets[i].type   = m_impl->types.at(ts.extractor);
            datasets[i].sensor = ts.sensor;
            datasets[i].data   = std::move(timeseries);
          } else {
            // append to existing
            auto visitor = [&](auto & x) {
              const auto & ts_deref = std::get<std::decay_t<decltype(x)>>(timeseries);
              std::move(ts_deref.begin(), ts_deref.end(), std::back_inserter(x));
            };
            std::visit(visitor, datasets[i].data);
          }
        }
      }
    }
  }

  spdlog::info("Summary:");
  for (const auto & dataset : datasets) {
    spdlog::info(
      " -{}: {} samples of type {}",
      dataset.sensor,
      std::visit([](const auto & x) { return x.size(); }, dataset.data),
      magic_enum::enum_name(dataset.type));
  }
  return datasets;
}

}  // namespace smooth::calib
