// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <optional>

#include "transform.hpp"

namespace smooth::calib {

/// @brief Subsampling data transform.
class Subsample final : public Transform
{
public:
  /// @brief Configuration.
  struct Config
  {
    /// @brief Type of subsampling
    enum class Type {
      DT,     /// @brief Subsamples so that successive samples are spaced at least 'dt' in time
      DK,     /// @brief Select every k samples
      TOTAL,  /// @brief Select a total of k samples
    } type{Type::TOTAL};

    std::optional<std::chrono::nanoseconds> dt{};  /// @brief Time spacing for Type::DT
    std::optional<std::size_t> k{};                /// @brief Parameter for Type::DK and Type::LINSPACE
  };

  Subsample(const Config & config);

  ~Subsample() override;

  Dataset apply(const Dataset & dataset) const override;

private:
  Config m_config{};
};

}  // namespace smooth::calib
