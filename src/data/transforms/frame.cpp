// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/data/transforms/frame.hpp"

#include <boost/hana/adapt_struct.hpp>

#include <ezconfig/yaml.hpp>
#include <ezconfig/yaml_types/hana.hpp>
#include <ezconfig/yaml_types/smooth.hpp>
#include <ezconfig/yaml_types/stl.hpp>

namespace smooth::calib {

Frame::Frame(const Frame::Config & config) : m_config(config) {}

Frame::~Frame() = default;

Dataset Frame::apply(const Dataset & dataset) const
{
  Dataset result = dataset;

  if (std::holds_alternative<TypedTimeSeries<SE3d>>(result)) {
    for (auto & sample : std::get<TypedTimeSeries<SE3d>>(result)) {
      if (m_config.T_left.has_value()) { sample.y = m_config.T_left.value() * sample.y; }
      if (m_config.T_right.has_value()) { sample.y = sample.y * m_config.T_right.value(); }
    }
  } else if (std::holds_alternative<TypedTimeSeries<Vec3d>>(result)) {
    for (auto & sample : std::get<TypedTimeSeries<Vec3d>>(result)) {
      if (m_config.T_left.has_value()) {
        sample.y = m_config.T_left.value() * sample.y;
      } else {
        throw std::invalid_argument("Frame: T_left is empty, transform does nothing.");
      }
      if (m_config.T_right.has_value()) { throw std::invalid_argument("Frame: T_right not valid for Vec3 data."); }
    }
  }

  return result;
}

}  // namespace smooth::calib

BOOST_HANA_ADAPT_STRUCT(smooth::calib::Frame::Config, T_left, T_right);

EZ_YAML_REGISTER(smooth::calib::Transform, "!frame", smooth::calib::Frame, smooth::calib::Frame::Config);
