// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "../sensors/sensor.hpp"

namespace smooth::calib {

class Camera : public Sensor
{
public:
  /// @brief Constructor.
  Camera(std::string name = "camera");

  /// @brief Extract x focal length from intrinsics vector.
  static auto & Fx(MaybeConstRn auto & intr) { return intr(0); }
  /// @brief Extract y focal length from intrinsics vector.
  static auto & Fy(MaybeConstRn auto & intr) { return intr(1); }
  /// @brief Extract x pixel offset from intrinsics vector.
  static auto & Cx(MaybeConstRn auto & intr) { return intr(2); }
  /// @brief Extract y pixel offset from intrinsics vector.
  static auto & Cy(MaybeConstRn auto & intr) { return intr(3); }
  /// @brief Extract distortion vector from intrinsics vector.
  static auto Distortion(MaybeConstRn auto & intr) -> MaybeConstRnRef<decltype(intr), 5>
  {
    return intr.template segment<5>(4);
  }
};

}  // namespace smooth::calib
