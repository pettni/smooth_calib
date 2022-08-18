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

namespace YAML {
class Node;
};

namespace smooth::calib {

///////////////////////////////////////////////////
////              VARIABLE TYPES               ////
///////////////////////////////////////////////////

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
  Eigen::Vector<double, N> prior{};
  /// @brief Standard deviation. Set members to -1 to fix variable elements to prior.
  Eigen::Vector<double, N> stdev{};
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
  RnVariableConfig<1>,
  SE3VariableConfig,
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
////                 DATA TYPES                ////
///////////////////////////////////////////////////

template<std::size_t N>
struct RnSample
{
  /// @brief Time when sample was collected.
  std::chrono::nanoseconds t_S;
  /// @brief Measurement value [SI units].
  Eigen::Vector<double, N> y;
};

// clang-format off
using Sample = std::variant<
  RnSample<2>,
  RnSample<3>
>;
// clang-format on

struct SingleSensorData
{
  /// @brief Name of sensor that collected the data.
  std::string sensor{};
  /// @brief Data collected by sensor.
  std::vector<Sample> data{};
};

// clang-format off
using SensorData = std::variant<
  SingleSensorData
>;
// clang-format on

///////////////////////////////////////////////////
////        DATA SOURCE CONFIGURAITON         /////
///////////////////////////////////////////////////

struct RosBagConfig
{
  /// @brief Rosbag filename.
  std::filesystem::path filename{};

  struct Topic
  {
    /// @brief Topic name
    std::string topic_name{};
    /// @brief Topic type
    std::string topic_type{};
    /// @brief Sensor name. If unset, topic frame name is used to identify sensor.
    std::optional<std::string> sensor_name{};
  };

  /// @brief Topics to read.
  std::vector<Topic> topics{};
  /// @brief Time to start reading (measured from first time in bag). If unset, read from beginning.
  std::optional<std::chrono::milliseconds> t_beg{};
  /// @brief Length of time to read (measured from t_beg). If unset, read until end.
  std::optional<std::chrono::milliseconds> t_len{};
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
  std::vector<RosBagConfig> data_sources{};
  /// @brief Calibration settings.
  Calibrator::Config config{};

  /**
   * @brief Read CalibrationConfig from a YAML file.
   */
  static CalibrationConfig Create(const YAML::Node & yaml);
};

}  // namespace smooth::calib
