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
    /// @brief Number of trajectory points to plot
    std::size_t num_traj_pts{200};
    /// @brief Wait for keypress before each step.
    bool wait_for_keypress{false};

    /// @brief Factory returning default-constructed Config.
    static Config Default() { return Config{}; }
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
    const Config & config = Config::Default());

  /**
   * @brief Destructor.
   */
  ~Visualizer();

  /**
   * @brief Update visualization.
   *
   * @param vm variable manager.
   * @return true if visualization window is closed.
   *
   * @note blocks until keypress if Config::wait_for_keypress = true.
   */
  bool update(const VariableManager & vm);

private:
  /**
   * @brief Visualization loop running in separate thread.
   */
  void viz_loop();

  struct Impl;
  std::unique_ptr<Impl> m_impl;

  Config m_config;
};

}  // namespace smooth::calib
