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
#include "sensors/sensor.hpp"
#include "residuals/ndt_residual.hpp"
#include "variable.hpp"

namespace YAML {
class Node;
};

namespace smooth::calib {

///////////////////////////////////////////////////
////              VARIABLE TYPES               ////
///////////////////////////////////////////////////

struct VariableConfig
{
  virtual ~VariableConfig() = default;

  /**
   * @brief Create variable from config.
   */
  virtual std::shared_ptr<VarBase> create_variable() const = 0;
};

struct ScalarVariableConfig : public VariableConfig
{
  /// @brief Prior value
  double prior{0.};
  /// @brief Standard deviation. Set to -1 to fix value.
  double stdev{-1.};

  std::shared_ptr<VarBase> create_variable() const override;
};

struct SE3VariableConfig : public VariableConfig
{
  /// @brief Transformation prior.
  SE3d prior{SE3d::Identity()};
  /// @brief Standard deviation. Set members to -1 to fix variable elements to prior.
  Tangent<SE3d> stdev{-Tangent<SE3d>::Ones()};
  /// @brief Parent frame. If empty, parent frame is the body frame.
  std::optional<std::string> parent{};

  std::shared_ptr<VarBase> create_variable() const override;
};

template<int N>
struct RnVariableConfig
{
  /// @brief Prior value.
  Eigen::Vector<double, N> prior{Eigen::Vector<double, N>::Zero()};
  /// @brief Standard deviation. Set members to -1 to fix variable elements to prior.
  Eigen::Vector<double, N> stdev{-Eigen::Vector<double, N>::Ones()};
};

struct ThreeAxisIntrinsicsVariableConfig : public VariableConfig
{
  /// @brief Bias variable.
  RnVariableConfig<3> bias{};
  /// @brief Scaling variable.
  RnVariableConfig<3> scaling{};
  /// @brief Cross sensitivity variable.
  RnVariableConfig<6> cross_sensitivity{};

  std::shared_ptr<VarBase> create_variable() const override;
};

struct PinholeIntrinsicsVariableConfig : public VariableConfig
{
  /// @brief Camera matrix [fx, fy, cx, cy]
  RnVariableConfig<4> camera_matrix{};
  /// @brief Distortion parameters
  RnVariableConfig<5> distortion{};

  std::shared_ptr<VarBase> create_variable() const override;
};

///////////////////////////////////////////////////
////               SENSOR TYPES                ////
///////////////////////////////////////////////////

struct SensorConfig
{
public:
  virtual ~SensorConfig() = default;

  virtual std::shared_ptr<Sensor>
  create_sensor(const std::unordered_map<std::string, std::shared_ptr<VarBase>> & vars) const = 0;

protected:
  using VariableMap = std::unordered_map<std::string, std::shared_ptr<VarBase>>;

  static void set_frame_var(std::shared_ptr<Sensor> & sensor, const std::string & var_name, const VariableMap & vars);

  static void set_clock_var(
    std::shared_ptr<Sensor> & sensor, const std::optional<std::string> & var_name, const VariableMap & vars);

  static void set_intr_var(std::shared_ptr<Sensor> & sensor, const std::string & var_name, const VariableMap & vars);
};

struct AccelerometerConfig : public SensorConfig
{
  /// @brief Name of an SE3VariableConfig
  std::string frame{};
  /// @brief Name of a RnVariableConfig<1>
  std::optional<std::string> clock{};
  /// @brief Name of a ThreeAxisIntrinsicsVariableConfig
  std::string intrinsics{};

  std::shared_ptr<Sensor> create_sensor(const VariableMap & vars) const override;
};

struct CameraConfig : public SensorConfig
{
  /// @brief Name of an SE3VariableConfig
  std::string frame{};
  /// @brief Name of a RnVariableConfig<1>
  std::optional<std::string> clock{};
  /// @brief Name of a PinholeIntrinsicsVariableConfig
  std::string intrinsics{};

  std::shared_ptr<Sensor> create_sensor(const VariableMap & vars) const override;
};

struct GyroConfig : public SensorConfig
{
  /// @brief Name of an SE3VariableConfig
  std::string frame{};
  /// @brief Name of a RnVariableConfig<1>
  std::optional<std::string> clock{};
  /// @brief Name of a ThreeAxisIntrinsicsVariableConfig
  std::string intrinsics{};

  std::shared_ptr<Sensor> create_sensor(const VariableMap & vars) const override;
};

struct LidarConfig : public SensorConfig
{
  /// @brief Name of an SE3VariableConfig
  std::string frame{};
  /// @brief Name of a RnVariableConfig<1>
  std::optional<std::string> clock{};

  std::shared_ptr<Sensor> create_sensor(const VariableMap & vars) const override;
};

struct MagnetometerConfig : public SensorConfig
{
  /// @brief Name of an SE3VariableConfig
  std::string frame{};
  /// @brief Name of a RnVariableConfig<1>
  std::optional<std::string> clock{};
  /// @brief Name of a RnVariableConfig<-1>
  std::string inclination{};

  std::shared_ptr<Sensor> create_sensor(const VariableMap & vars) const override;
};

///////////////////////////////////////////////////
////           RESIDUAL GENERATION            /////
///////////////////////////////////////////////////

struct ResidualConfig
{
  using DataMap   = std::unordered_map<std::string, Dataset>;
  using SensorMap = std::unordered_map<std::string, std::shared_ptr<Sensor>>;

  virtual ~ResidualConfig() = default;

  virtual std::vector<std::shared_ptr<Residual>>
  create_residuals(const std::chrono::nanoseconds t0, const DataMap & data, const SensorMap & sensors) const = 0;
};

struct MeasurementResidualConfig : public ResidualConfig
{
  /// @brief Name of dataset
  std::string dataset{};
  /// @brief Name of sensor
  std::string sensor{};
};

struct AccelerationResidualConfig : public MeasurementResidualConfig
{
  /// @brief Residual standard deviation
  Eigen::Vector3d sqrt_inf{};
  /// @brief Gravity acceleration.
  double g = 9.81;

  virtual std::vector<std::shared_ptr<Residual>>
  create_residuals(const std::chrono::nanoseconds t0, const DataMap & data, const SensorMap & sensors) const override;
};

struct LandmarkPixelResidualConfig : public MeasurementResidualConfig
{
  /// @brief Residual standard deviation
  Eigen::Vector2d sqrt_inf_px{};
  Eigen::Vector3d sqrt_inf_lm{};

  virtual std::vector<std::shared_ptr<Residual>>
  create_residuals(const std::chrono::nanoseconds t0, const DataMap & data, const SensorMap & sensors) const override;
};

struct MagneticFieldResidualConfig : public MeasurementResidualConfig
{
  /// @brief Residual standard deviation
  Eigen::Vector3d sqrt_inf{};

  virtual std::vector<std::shared_ptr<Residual>>
  create_residuals(const std::chrono::nanoseconds t0, const DataMap & data, const SensorMap & sensors) const override;
};

struct RateResidualConfig : public MeasurementResidualConfig
{
  /// @brief Residual standard deviation
  Eigen::Vector3d sqrt_inf{};

  virtual std::vector<std::shared_ptr<Residual>>
  create_residuals(const std::chrono::nanoseconds t0, const DataMap & data, const SensorMap & sensors) const override;
};

struct NdtResidualConfig : public ResidualConfig
{
  /// @brief Name of dataset
  std::string dataset{};
  /// @brief Name of sensor
  std::string sensor{};
  /// @brief Discretization parameters
  NdtResidual::Config discretization{};

  virtual std::vector<std::shared_ptr<Residual>>
  create_residuals(const std::chrono::nanoseconds t0, const DataMap & data, const SensorMap & sensors) const override;
};

///////////////////////////////////////////////////
////        CALIBRATION CONFIGURAITON         /////
///////////////////////////////////////////////////

struct CalibrationProblem
{
  std::unordered_map<std::string, std::shared_ptr<VarBase>> variables{};
  std::unordered_map<std::string, std::shared_ptr<Sensor>> sensors{};
  std::vector<std::shared_ptr<Residual>> residuals{};
  std::unordered_map<std::string, Dataset> datasets{};
};

struct CalibrationConfig
{
  /// @brief Calibration variables.
  std::unordered_map<std::string, std::shared_ptr<VariableConfig>> variables{};
  /// @brief Sensors.
  std::unordered_map<std::string, std::shared_ptr<SensorConfig>> sensors{};
  /// @brief Data sources.
  std::vector<std::shared_ptr<DataSourceConfig>> data_sources{};
  /// @brief Residual generation.
  std::vector<std::shared_ptr<ResidualConfig>> residuals{};
  /// @brief Calibration settings.
  Calibrator::Config config{};

  /// @brief Create default factories.
  static void AddDefaultFactories();

  ///@brief Read calibration config from yaml.
  static CalibrationConfig Create(const YAML::Node & yaml);
};

/**
 * @brief Read CalibrationConfig from a YAML file.
 */
CalibrationProblem create_problem(const CalibrationConfig & config);

}  // namespace smooth::calib
