#include "smooth/calib/data/transforms/frame.hpp"

namespace smooth::calib {

Frame::Frame(const Frame::Config & config) : m_config(config) {}

Frame::~Frame() = default;

void Frame::apply(Dataset & dataset) const
{
  if (std::holds_alternative<TypedTimeSeries<SE3d>>(dataset)) {
    for (auto & sample : std::get<TypedTimeSeries<SE3d>>(dataset)) {
      if (m_config.T_left.has_value()) { sample.y = m_config.T_left.value() * sample.y; }
      if (m_config.T_right.has_value()) { sample.y = sample.y * m_config.T_right.value(); }
    }
  } else if (std::holds_alternative<TypedTimeSeries<Vec3d>>(dataset)) {
    for (auto & sample : std::get<TypedTimeSeries<Vec3d>>(dataset)) {
      if (m_config.T_left.has_value()) {
        sample.y = m_config.T_left.value() * sample.y;
      } else {
        throw std::invalid_argument("Frame: T_left is empty, transform does nothing.");
      }
      if (m_config.T_right.has_value()) {
        throw std::invalid_argument("Frame: T_right not valid for Vec3 data.");
      }
    }
  }
}

}  // namespace smooth::calib
