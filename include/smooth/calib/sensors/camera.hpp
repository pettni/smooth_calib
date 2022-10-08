// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "../sensors/sensor.hpp"

namespace smooth::calib {

struct PinholeIntrinsicsVariableConfig : public VarBase::Config
{
  /// @brief Camera matrix [fx, fy, cx, cy]
  RnVariableConfig<4> camera_matrix{};
  /// @brief Distortion parameters
  RnVariableConfig<5> distortion{};

  std::shared_ptr<VarBase> create_variable() const override;
};

class Camera : public Sensor
{
public:
  struct Config : public Sensor::Config
  {
    /// @brief Name of an SE3VariableConfig
    std::string frame{};
    /// @brief Name of a RnVariableConfig<1>
    std::optional<std::string> clock{};
    /// @brief Name of a PinholeIntrinsicsVariableConfig
    std::string intrinsics{};

    std::shared_ptr<Sensor> create_sensor(const VariableMap & vars) const override;
  };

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
