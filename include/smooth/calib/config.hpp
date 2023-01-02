// Copyright (C) 2022 Petter Nilsson. MIT License.

/**
 * @file
 * @brief Config structs.
 */

#pragma once

#include <chrono>
#include <optional>
#include <string>
#include <unordered_map>
#include <variant>

#include <smooth/se3.hpp>

#include "calibrator.hpp"
#include "data/rosbag_source.hpp"
#include "data/transforms/transform.hpp"
#include "residuals/ndt_residual.hpp"
#include "sensors/sensor.hpp"
#include "variables/variable.hpp"

namespace YAML {
class Node;
};

namespace smooth::calib {

/**
 * @brief Settings for a dataset transformation.
 */
struct TransformConfig
{
  /// @brief Input dataset name.
  std::string input{};
  /// @brief Output dataset name.
  std::string output{};
  /// @brief Dataset transform.
  std::shared_ptr<Transform> transform{};
};

/**
 * @brief Calibration problem description.
 */
struct CalibrationProblem
{
  struct Config
  {
    /// @brief Calibration variables.
    std::unordered_map<std::string, std::shared_ptr<VarBase>> variables{};
    /// @brief Sensors.
    std::unordered_map<std::string, std::shared_ptr<Sensor::Config>> sensors{};
    /// @brief Data sources.
    std::vector<std::shared_ptr<DataSource>> data_sources{};
    /// @brief Dataset transforms.
    std::vector<TransformConfig> transforms{};
    /// @brief Residual generation.
    std::vector<std::shared_ptr<Residual::Config>> residuals{};
    /// @brief Calibration settings.
    Calibrator::Config config{};

    /// @brief Create default factories.
    static void AddDefaultFactories();

    ///@brief Read calibration config from yaml.
    static Config FromYaml(const YAML::Node & yaml);
  };

  std::unordered_map<std::string, std::shared_ptr<VarBase>> variables{};
  std::unordered_map<std::string, std::shared_ptr<Sensor>> sensors{};
  std::unordered_map<std::string, Dataset> datasets{};
  std::vector<std::shared_ptr<Residual>> residuals{};
};

/**
 * @brief Read CalibrationConfig from a YAML file.
 */
CalibrationProblem create_problem(const CalibrationProblem::Config & config);

}  // namespace smooth::calib
