// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "data_source.hpp"

namespace smooth::calib {

/**
 * @brief Reads angular velocity from an Imu message.
 */
struct ImuReaderRate
{
  using MsgType = sensor_msgs::msg::Imu;
  std::string frame(const MsgType & msg) const;
  TypedTimeSeries<Vec3d> operator()(const MsgType & msg) const;
};

/**
 * @brief Reads linear acceleration from an Imu message.
 */
struct ImuReaderLinearAcceleration
{
  using MsgType = sensor_msgs::msg::Imu;
  std::string frame(const MsgType & msg) const;
  TypedTimeSeries<Vec3d> operator()(const MsgType & msg) const;
};

/**
 * @brief Reads magnetic field from an Imu message.
 */
struct MagneticFieldReader
{
  using MsgType = sensor_msgs::msg::MagneticField;
  std::string frame(const MsgType & msg) const;
  TypedTimeSeries<Vec3d> operator()(const MsgType & msg) const;
};

/**
 * @brief Reads 3D points from a PointCloud2 message.
 *
 * @note Skips any NaN points.
 */
struct Pointcloud2Reader
{
  using MsgType = sensor_msgs::msg::PointCloud2;
  std::string frame(const MsgType & msg) const;
  TypedTimeSeries<Vec3d> operator()(const MsgType & msg) const;
};

/**
 * @brief Reads poses from an Odometry message.
 */
struct OdometryReaderPose
{
  using MsgType = nav_msgs::msg::Odometry;
  std::string frame(const MsgType & msg) const;
  TypedTimeSeries<SE3d> operator()(const MsgType & msg) const;
};

}  // namespace smooth::calib
