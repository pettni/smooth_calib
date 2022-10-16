// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/data/rosbag_topic_readers.hpp"

#include <rclcpp/time.hpp>
#include <smooth/compat/ros.hpp>
#include <smooth/se3.hpp>

#include "pcl_iterator.hpp"
namespace smooth::calib {

Eigen::Vector3d from_ros(const geometry_msgs::msg::Vector3 & x) { return {x.x, x.y, x.z}; }

inline std::chrono::nanoseconds from_ros(const builtin_interfaces::msg::Time & x)
{
  return std::chrono::nanoseconds{rclcpp::Time(x).nanoseconds()};
}

std::string ImuReaderRate::frame(const MsgType & msg) const { return msg.header.frame_id; }

TypedTimeSeries<Vec3d> ImuReaderRate::operator()(const MsgType & msg) const
{
  return TypedTimeSeries<Vec3d>{{
    .t_S = from_ros(msg.header.stamp),
    .y   = from_ros(msg.angular_velocity),
  }};
}

std::string ImuReaderLinearAcceleration::frame(const MsgType & msg) const { return msg.header.frame_id; }

TypedTimeSeries<Vec3d> ImuReaderLinearAcceleration::operator()(const MsgType & msg) const
{
  return TypedTimeSeries<Vec3d>{{
    .t_S = from_ros(msg.header.stamp),
    .y   = from_ros(msg.linear_acceleration),
  }};
}

std::string MagneticFieldReader::frame(const MsgType & msg) const { return msg.header.frame_id; }

TypedTimeSeries<Vec3d> MagneticFieldReader::operator()(const MsgType & msg) const
{
  return TypedTimeSeries<Vec3d>{{
    .t_S = from_ros(msg.header.stamp),
    .y   = from_ros(msg.magnetic_field),
  }};
}

std::string Pointcloud2Reader::frame(const MsgType & msg) const { return msg.header.frame_id; }

TypedTimeSeries<Vec3d> Pointcloud2Reader::operator()(const MsgType & msg) const
{
  const auto t_S = from_ros(msg.header.stamp);
  TypedTimeSeries<Vec3d> ret{};
  for (PointCloud2Iterator it{msg}; it; ++it) {
    Vec3d y = (*it).cast<double>();
    if (y.array().isFinite().all()) { ret.push_back(TypedSample<Vec3d>{.t_S = t_S, .y = (*it).cast<double>()}); }
  }
  return ret;
}

std::string OdometryReaderPose::frame(const MsgType & msg) const { return msg.child_frame_id; }

TypedTimeSeries<SE3d> OdometryReaderPose::operator()(const MsgType & msg) const
{
  return TypedTimeSeries<SE3d>{{
    .t_S = from_ros(msg.header.stamp),
    .y   = Map<const geometry_msgs::msg::Pose>(msg.pose.pose),
  }};
}

}  // namespace smooth::calib
