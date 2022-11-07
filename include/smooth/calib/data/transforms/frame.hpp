// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <optional>

#include <smooth/se3.hpp>

#include "transform.hpp"

namespace smooth::calib {

/**
 * @brief Frame change data transform
 *
 * For Vec3d data this transform is x |-> T_left * x
 *
 * For SE3d data this transform is  X |-> T_left * X * T_right
 */
class Frame final : public Transform
{
public:
  /// @brief Configuration.
  struct Config
  {
    /// @brief Frame transform to apply on the left.
    std::optional<SE3d> T_left{};
    /// @brief Frame transform to apply on the right (only valid for SE3 data).
    std::optional<SE3d> T_right{};
  };

  Frame(const Config & config);

  ~Frame() override;

  Dataset apply(const Dataset & dataset) const override;

private:
  Config m_config{};
};

}  // namespace smooth::calib
