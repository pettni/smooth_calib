// Copyright (C) 2022 Petter Nilsson. MIT License.

/**
 * @file
 * @brief Config structs.
 */

#pragma once

#include <chrono>
#include <filesystem>
#include <optional>
#include <string>
#include <unordered_map>
#include <variant>

#include <Eigen/Core>
#include <smooth/se3.hpp>

#include "calibrator.hpp"
#include "data/rosbag_source.hpp"

namespace YAML {
class Node;
};

namespace smooth::calib {

///////////////////////////////////////////////////
////              VARIABLE TYPES               ////
///////////////////////////////////////////////////

struct ScalarVariableConfig
{
  /// @brief Prior value
  double prior{0.};
  /// @brief Standard deviation. Set to -1 to fix value.
  double stdev{-1.};
};

struct SE3VariableConfig
{
  /// @brief Transformation prior.
  SE3d prior{SE3d::Identity()};
  /// @brief Standard deviation. Set members to -1 to fix variable elements to prior.
  Tangent<SE3d> stdev{-Tangent<SE3d>::Ones()};
  /// @brief Parent frame. If empty, parent frame is the body frame.
  std::optional<std::string> parent{};
};

template<int N>
struct RnVariableConfig
{
  /// @brief Prior value.
  Eigen::Vector<double, N> prior{Eigen::Vector<double, N>::Zero()};
  /// @brief Standard deviation. Set members to -1 to fix variable elements to prior.
  Eigen::Vector<double, N> stdev{-Eigen::Vector<double, N>::Ones()};
};

struct ThreeAxisIntrinsicsVariableConfig
{
  /// @brief Bias variable.
  RnVariableConfig<3> bias{};
  /// @brief Scaling variable.
  RnVariableConfig<3> scaling{};
  /// @brief Cross sensitivity variable.
  RnVariableConfig<6> cross_sensitivity{};
};

struct PinholeIntrinsicsVariableConfig
{
  RnVariableConfig<4> camera_matrix{};
  RnVariableConfig<5> distortion{};
};

// clang-format off
using VariableConfig = std::variant<
  PinholeIntrinsicsVariableConfig,
  SE3VariableConfig,
  ScalarVariableConfig,
  ThreeAxisIntrinsicsVariableConfig
>;
// clang-format on

///////////////////////////////////////////////////
////               SENSOR TYPES                ////
///////////////////////////////////////////////////

struct AccelerometerConfig
{
  /// @brief Name of an SE3VariableConfig
  std::string frame{};
  /// @brief Name of a RnVariableConfig<1>
  std::optional<std::string> clock{};
  /// @brief Name of a ThreeAxisIntrinsicsVariableConfig
  std::string intrinsics{};
};

struct CameraConfig
{
  /// @brief Name of an SE3VariableConfig
  std::string frame{};
  /// @brief Name of a RnVariableConfig<1>
  std::optional<std::string> clock{};
  /// @brief Name of a PinholeIntrinsicsVariableConfig
  std::string intrinsics{};
};

struct GyroConfig
{
  /// @brief Name of an SE3VariableConfig
  std::string frame{};
  /// @brief Name of a RnVariableConfig<1>
  std::optional<std::string> clock{};
  /// @brief Name of a ThreeAxisIntrinsicsVariableConfig
  std::string intrinsics{};
};

struct LidarConfig
{
  /// @brief Name of an SE3VariableConfig
  std::string frame{};
  /// @brief Name of a RnVariableConfig<1>
  std::optional<std::string> clock{};
};

struct MagnetometerConfig
{
  /// @brief Name of an SE3VariableConfig
  std::string frame{};
  /// @brief Name of a RnVariableConfig<1>
  std::optional<std::string> clock{};
  /// @brief Name of a RnVariableConfig<1>
  std::string inclination{};
};

// clang-format off
using SensorConfig = std::variant<
  AccelerometerConfig,
  CameraConfig,
  GyroConfig,
  LidarConfig,
  MagnetometerConfig
>;
// clang-format on

///////////////////////////////////////////////////
////        DATA SOURCE CONFIGURAITON         /////
///////////////////////////////////////////////////

// clang-format off
using DataSourceConfig = std::variant<
  RosbagSource::Config
>;
// clang-format on

///////////////////////////////////////////////////
////           RESIDUAL GENERATION            /////
///////////////////////////////////////////////////

struct ResidualConfig
{
  /// @brief Residual type
  std::string type{};
  /// @brief Name of dataset
  std::string dataset{};
  /// @brief Name of sensor
  std::string sensor{};
};

///////////////////////////////////////////////////
////        CALIBRATION CONFIGURAITON         /////
///////////////////////////////////////////////////

struct CalibrationConfig
{
  /// @brief Calibration variables.
  std::unordered_map<std::string, VariableConfig> variables{};
  /// @brief Sensors.
  std::unordered_map<std::string, SensorConfig> sensors{};
  /// @brief Data sources.
  std::vector<DataSourceConfig> data_sources{};
  /// @brief Residual generation.
  std::vector<ResidualConfig> residuals{};

  /// @brief Calibration settings.
  Calibrator::Config config{};

  /**
   * @brief Read CalibrationConfig from a YAML file.
   */
  static CalibrationConfig Create(const YAML::Node & yaml);
};

}  // namespace smooth::calib
