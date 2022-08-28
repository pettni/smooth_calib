// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <cstdint>

#include <Eigen/Core>
#include <sensor_msgs/msg/point_cloud2.hpp>

/**
 * @brief Simple iterator over XYZ ROS PointCloud2 messages.
 */
struct PointCloud2Iterator
{
  explicit inline PointCloud2Iterator(const sensor_msgs::msg::PointCloud2 & msg)
      : m_step(msg.point_step), m_ptr(msg.data.data()),
        m_ptr_end(msg.data.data() + msg.width * msg.height * msg.point_step)
  {
    if (
      msg.fields[0].name != "x" || msg.fields[0].offset != 0
      || msg.fields[0].datatype != sensor_msgs::msg::PointField::FLOAT32) {
      throw std::runtime_error("x float field not at pos 0");
    }
    if (
      msg.fields[1].name != "y" || msg.fields[1].offset != 4
      || msg.fields[1].datatype != sensor_msgs::msg::PointField::FLOAT32) {
      throw std::runtime_error("y float field not at pos 1");
    }
    if (
      msg.fields[2].name != "z" || msg.fields[2].offset != 8
      || msg.fields[2].datatype != sensor_msgs::msg::PointField::FLOAT32) {
      throw std::runtime_error("z float field not at pos 2");
    }
  }

  inline operator bool() const { return m_ptr < m_ptr_end; }

  inline Eigen::Map<const Eigen::Vector3f> operator*() const
  {
    return Eigen::Map<const Eigen::Vector3f>(reinterpret_cast<const float *>(m_ptr));
  }

  inline PointCloud2Iterator & operator++()
  {
    m_ptr += m_step;
    return *this;
  }

private:
  uint32_t m_step;
  const uint8_t * m_ptr;
  const uint8_t * const m_ptr_end;
};
