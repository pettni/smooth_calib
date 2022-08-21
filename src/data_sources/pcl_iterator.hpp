// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <cstdint>

#include <Eigen/Core>
#include <sensor_msgs/msg/point_cloud2.hpp>

/**
 * @brief Simple iterator over XYZ ROS PointCloud2 messages.
 */
struct PclIterator
{
  explicit inline PclIterator(const sensor_msgs::msg::PointCloud2 & msg)
      : pt_step_(msg.point_step), data_ptr_(msg.data.data()),
        data_ptr_end_(msg.data.data() + msg.width * msg.height * msg.point_step)
  {
    if (
      msg.fields[0].name != "x" || msg.fields[0].offset != 0
      || msg.fields[0].datatype != sensor_msgs::msg::PointField::FLOAT32) {
      throw std::runtime_error("x field not proper");
    }
    if (
      msg.fields[1].name != "y" || msg.fields[1].offset != 4
      || msg.fields[1].datatype != sensor_msgs::msg::PointField::FLOAT32) {
      throw std::runtime_error("y field not proper");
    }
    if (
      msg.fields[2].name != "z" || msg.fields[2].offset != 8
      || msg.fields[2].datatype != sensor_msgs::msg::PointField::FLOAT32) {
      throw std::runtime_error("z field not proper");
    }
  }

  inline operator bool() const { return data_ptr_ < data_ptr_end_; }

  inline Eigen::Map<const Eigen::Vector3f> operator*() const
  {
    return Eigen::Map<const Eigen::Vector3f>(reinterpret_cast<const float *>(data_ptr_));
  }

  inline PclIterator & operator++()
  {
    data_ptr_ += pt_step_;
    return *this;
  }

  inline PclIterator & operator+=(std::size_t i)
  {
    data_ptr_ += i * pt_step_;
    return *this;
  }

private:
  uint32_t pt_step_;
  uint8_t const * data_ptr_;
  uint8_t const * data_ptr_end_;
};
