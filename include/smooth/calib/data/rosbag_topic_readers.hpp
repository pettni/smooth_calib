// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "data_source.hpp"

namespace smooth::calib {

struct ImuReaderRate
{
  using MsgType = sensor_msgs::msg::Imu;
  std::string frame(const MsgType & msg) const;
  TypedTimeSeries<Vec3d> operator()(const MsgType & msg) const;
};

struct ImuReaderLinearAcceleration
{
  using MsgType = sensor_msgs::msg::Imu;
  std::string frame(const MsgType & msg) const;
  TypedTimeSeries<Vec3d> operator()(const MsgType & msg) const;
};

struct Pointcloud2Reader
{
  using MsgType = sensor_msgs::msg::PointCloud2;
  std::string frame(const MsgType & msg) const;
  TypedTimeSeries<Vec3d> operator()(const MsgType & msg) const;
};

struct OdometryReaderPose
{
  using MsgType = nav_msgs::msg::Odometry;
  std::string frame(const MsgType & msg) const;
  TypedTimeSeries<SE3d> operator()(const MsgType & msg) const;
};

}  // namespace smooth::calib
