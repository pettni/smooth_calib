// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <memory>
#include <vector>

#include "residuals/residual.hpp"
#include "sensors/sensor.hpp"
#include "variable_manager.hpp"

namespace smooth::calib {

/**
 * @brief The visualizer visualizes the current state of the calibration.
 */
class Visualizer
{
public:
  /// @brief Settigns for visualizer
  struct Config
  {
    /// @brief Spacing between trajectory points.
    double dt{1};
  };

  /**
   * @brief Constructor.
   *
   * @param sensors sensors to visualize.
   * @param residuals residuals to visualize.
   * @param config settings.
   */
  Visualizer(
    const std::vector<std::shared_ptr<const Sensor>> & sensors,
    const std::vector<std::shared_ptr<const Residual>> & residuals,
    const Config & config);

  /**
   * @brief Constructor with default config.
   *
   * @param sensors sensors to visualize.
   * @param residuals residuals to visualize.
   *
   * @note Required due to a compiler bug for default-initialized Config.
   */
  Visualizer(
    const std::vector<std::shared_ptr<const Sensor>> & sensors,
    const std::vector<std::shared_ptr<const Residual>> & residuals);

  ~Visualizer();

  /**
   * @brief Update visualization.
   *
   * @param vm variable manager.
   *
   * @return true if window is still open.
   */
  bool update(const VariableManager & vm);

private:
  struct Impl;
  std::unique_ptr<Impl> m_impl;

  Config m_config;
};

}  // namespace smooth::calib
