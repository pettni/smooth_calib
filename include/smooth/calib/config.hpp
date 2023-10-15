// Copyright (C) 2023 Petter Nilsson. MIT License.

/**
 * @file
 * @brief Read from yaml.
 */

#pragma once

#include "problem.hpp"

namespace YAML {
class Node;
};

namespace smooth::calib {

struct CalibrationProblemData
{
  std::unordered_map<std::string, std::shared_ptr<ExprBase>> exprs;
  std::unordered_map<std::string, std::shared_ptr<TrajBase>> trajs;
  std::unordered_map<std::string, std::shared_ptr<Sensor>> sensors;
  std::unordered_map<std::string, Dataset> datasets;
  std::vector<std::shared_ptr<Residual>> residuals;
};

/**
 * @brief Parse problem from a YAML file.
 */
CalibrationProblemData read_problem(const YAML::Node & cfg);

}  // namespace smooth::calib
