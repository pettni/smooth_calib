// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <optional>

#include "transform.hpp"

namespace smooth::calib {

/// @brief Subsampling data transform.
class Smoothen final : public Transform
{
public:
  /// @brief Configuration.
  struct Config
  {
    unsigned k{2};  /// @brief Polynomial degree
    unsigned n{2};  /// @brief Filter size (number of points on each side)
  };

  Smoothen(const Config & config);

  ~Smoothen() override;

  Dataset apply(const Dataset & dataset) const override;

private:
  Config m_config{};
};

}  // namespace smooth::calib
