// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/config.hpp"

#include <boost/hana/adapt_struct.hpp>
#include <spdlog/spdlog.h>

#include "smooth/calib/data/rosbag_source.hpp"
#include "smooth/calib/detail/yaml_impl.hpp"
#include "smooth/calib/sensors/accelerometer.hpp"
#include "smooth/calib/sensors/camera.hpp"
#include "smooth/calib/sensors/gyro.hpp"
#include "smooth/calib/sensors/lidar.hpp"
#include "smooth/calib/sensors/magnetometer.hpp"
#include "smooth/calib/yaml.hpp"

BOOST_HANA_ADAPT_STRUCT(smooth::calib::PinholeIntrinsicsVariableConfig, camera_matrix, distortion);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::RnVariableConfig<2>, prior, stdev);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::RnVariableConfig<3>, prior, stdev);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::RnVariableConfig<4>, prior, stdev);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::RnVariableConfig<5>, prior, stdev);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::RnVariableConfig<6>, prior, stdev);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::SE3VariableConfig, prior, stdev, parent);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::ScalarVariableConfig, prior, stdev);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::ThreeAxisIntrinsicsVariableConfig, bias, scaling, cross_sensitivity);

BOOST_HANA_ADAPT_STRUCT(smooth::calib::AccelerometerConfig, frame, clock, intrinsics);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::CameraConfig, frame, clock, intrinsics);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::GyroConfig, frame, clock, intrinsics);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::LidarConfig, frame, clock);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::MagnetometerConfig, frame, clock, inclination);

BOOST_HANA_ADAPT_STRUCT(smooth::calib::RosbagSource::Config, filename, datasets, t_beg, t_len);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::RosbagSource::Config::Dataset, name, topic, frame, extractor);

BOOST_HANA_ADAPT_STRUCT(smooth::calib::AccelerationResidualConfig, dataset, sensor);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::LandmarkPixelResidualConfig, dataset, sensor);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::MagneticFieldResidualConfig, dataset, sensor);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::RateResidualConfig, dataset, sensor);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::NdtResidualConfig, dataset, sensor);

BOOST_HANA_ADAPT_STRUCT(smooth::calib::CalibrationConfig, variables, sensors, data_sources, residuals /* , config */);

namespace smooth::calib {

std::shared_ptr<VarBase> ScalarVariableConfig::create_variable() const
{
  return Var<double>::Create(prior, Eigen::VectorXd{{stdev}});
}

std::shared_ptr<VarBase> SE3VariableConfig::create_variable() const
{
  if (parent.has_value()) { throw std::invalid_argument("parent frames not implemented..."); }

  return Var<SE3d>::Create(prior, stdev);
}

std::shared_ptr<VarBase> ThreeAxisIntrinsicsVariableConfig::create_variable() const
{
  Eigen::VectorXd prior(12), stdev(12);
  ThreeAxisSensor::Bias(prior)             = bias.prior;
  ThreeAxisSensor::Scaling(prior)          = scaling.prior;
  ThreeAxisSensor::CrossSensitivity(prior) = cross_sensitivity.prior;
  ThreeAxisSensor::Bias(stdev)             = bias.stdev;
  ThreeAxisSensor::Scaling(stdev)          = scaling.stdev;
  ThreeAxisSensor::CrossSensitivity(stdev) = cross_sensitivity.stdev;
  return Var<VecXd>::Create(prior, stdev);
}

std::shared_ptr<VarBase> PinholeIntrinsicsVariableConfig::create_variable() const
{
  Eigen::VectorXd prior(9), stdev(9);
  prior << camera_matrix.prior, distortion.prior;
  stdev << camera_matrix.stdev, distortion.stdev;
  return Var<VecXd>::Create(prior, stdev);
}

void SensorConfig::set_frame_var(
  std::shared_ptr<Sensor> & sensor, const std::string & var_name, const VariableMap & vars)
{
  if (!vars.contains(var_name) || std::dynamic_pointer_cast<Var<SE3d>>(vars.at(var_name)) == nullptr) {
    throw std::runtime_error(fmt::format("No SE3 variable {} found", var_name));
  }
  sensor->set_P_BS(std::dynamic_pointer_cast<Var<SE3d>>(vars.at(var_name)));
}

void SensorConfig::set_clock_var(
  std::shared_ptr<Sensor> & sensor, const std::optional<std::string> & var_name, const VariableMap & vars)
{
  if (var_name.has_value()) {
    if (!vars.contains(*var_name) || std::dynamic_pointer_cast<Var<double>>(vars.at(*var_name)) == nullptr) {
      throw std::runtime_error(fmt::format("No Scalar variable {} found", *var_name));
    }
    sensor->set_t_BS(std::dynamic_pointer_cast<Var<double>>(vars.at(*var_name)));
  } else {
    sensor->t_BS()->prior_std().setConstant(1, -1);
  }
}

void SensorConfig::set_intr_var(
  std::shared_ptr<Sensor> & sensor, const std::string & var_name, const VariableMap & vars)
{
  if (!vars.contains(var_name) || std::dynamic_pointer_cast<Var<VecXd>>(vars.at(var_name)) == nullptr) {
    throw std::runtime_error(fmt::format("No VecX variable {} found", var_name));
  }
  sensor->set_intr(std::dynamic_pointer_cast<Var<VecXd>>(vars.at(var_name)));
}

std::shared_ptr<Sensor> AccelerometerConfig::create_sensor(const VariableMap & vars) const
{
  std::shared_ptr<Sensor> sensor = std::make_shared<Accelerometer>();
  set_frame_var(sensor, frame, vars);
  set_clock_var(sensor, clock, vars);
  set_intr_var(sensor, intrinsics, vars);
  return sensor;
}

std::shared_ptr<Sensor> CameraConfig::create_sensor(const VariableMap & vars) const
{
  std::shared_ptr<Sensor> sensor = std::make_shared<Camera>();
  set_frame_var(sensor, frame, vars);
  set_clock_var(sensor, clock, vars);
  set_intr_var(sensor, intrinsics, vars);
  return sensor;
}

std::shared_ptr<Sensor> GyroConfig::create_sensor(const VariableMap & vars) const
{
  std::shared_ptr<Sensor> sensor = std::make_shared<Gyro>();
  set_frame_var(sensor, frame, vars);
  set_clock_var(sensor, clock, vars);
  set_intr_var(sensor, intrinsics, vars);
  return sensor;
}

std::shared_ptr<Sensor> LidarConfig::create_sensor(const VariableMap & vars) const
{
  std::shared_ptr<Sensor> sensor = std::make_shared<Lidar>();
  set_frame_var(sensor, frame, vars);
  set_clock_var(sensor, clock, vars);
  return sensor;
}

std::shared_ptr<Sensor> MagnetometerConfig::create_sensor(const VariableMap & vars) const
{
  std::shared_ptr<Sensor> sensor = std::make_shared<Magnetometer>();
  set_frame_var(sensor, frame, vars);
  set_clock_var(sensor, clock, vars);
  set_intr_var(sensor, inclination, vars);
  return sensor;
}

std::vector<std::shared_ptr<Residual>>
AccelerationResidualConfig::create_residuals(const DataMap &, const SensorMap &) const
{
  return {};
}
std::vector<std::shared_ptr<Residual>>
LandmarkPixelResidualConfig::create_residuals(const DataMap &, const SensorMap &) const
{
  return {};
}
std::vector<std::shared_ptr<Residual>>
MagneticFieldResidualConfig::create_residuals(const DataMap &, const SensorMap &) const
{
  return {};
}
std::vector<std::shared_ptr<Residual>> RateResidualConfig::create_residuals(const DataMap &, const SensorMap &) const
{
  return {};
}
std::vector<std::shared_ptr<Residual>> NdtResidualConfig::create_residuals(const DataMap &, const SensorMap &) const
{
  return {};
}

void CalibrationConfig::AddDefaultFactories()
{
  static bool called{false};
  if (!called) {
    // variables
    YamlIndustrialPark<VariableConfig>::AddCastFactory<PinholeIntrinsicsVariableConfig>("!PinholeIntrinsics");
    YamlIndustrialPark<VariableConfig>::AddCastFactory<SE3VariableConfig>("!SE3");
    YamlIndustrialPark<VariableConfig>::AddCastFactory<ScalarVariableConfig>("!Scalar");
    YamlIndustrialPark<VariableConfig>::AddCastFactory<ThreeAxisIntrinsicsVariableConfig>("!ThreeAxisIntrinsics");

    // sensors
    YamlIndustrialPark<SensorConfig>::AddCastFactory<AccelerometerConfig>("!Accelerometer");
    YamlIndustrialPark<SensorConfig>::AddCastFactory<CameraConfig>("!Camera");
    YamlIndustrialPark<SensorConfig>::AddCastFactory<GyroConfig>("!Gyro");
    YamlIndustrialPark<SensorConfig>::AddCastFactory<LidarConfig>("!Lidar");
    YamlIndustrialPark<SensorConfig>::AddCastFactory<MagnetometerConfig>("!Magnetometer");

    // data
    YamlIndustrialPark<DataSourceConfig>::AddCastFactory<RosbagSource::Config>("!Rosbag");

    // residuals
    YamlIndustrialPark<ResidualConfig>::AddCastFactory<AccelerationResidualConfig>("!Acceleration");
    YamlIndustrialPark<ResidualConfig>::AddCastFactory<LandmarkPixelResidualConfig>("!LandmarkPixel");
    YamlIndustrialPark<ResidualConfig>::AddCastFactory<MagneticFieldResidualConfig>("!MagneticField");
    YamlIndustrialPark<ResidualConfig>::AddCastFactory<RateResidualConfig>("!Rate");
    YamlIndustrialPark<ResidualConfig>::AddCastFactory<NdtResidualConfig>("!Ndt");
  }
  called = true;
}

CalibrationConfig CalibrationConfig::Create(const YAML::Node & yaml) { return yaml.as<CalibrationConfig>(); }

CalibrationProblem create_problem(const CalibrationConfig & config)
{
  spdlog::info("CREATING VARIABLES");
  std::unordered_map<std::string, std::shared_ptr<VarBase>> var_map{};
  for (const auto & [name, cfg] : config.variables) {
    var_map[name] = cfg->create_variable();
    spdlog::info(
      "  {:<20}   dof={:<2}   addr={}",
      name,
      var_map.at(name)->dof(),
      reinterpret_cast<void *>(var_map.at(name).get()));
  }

  spdlog::info("CREATING SENSORS");
  std::unordered_map<std::string, std::shared_ptr<Sensor>> sensor_map{};
  for (const auto & [name, cfg] : config.sensors) {
    sensor_map[name] = cfg->create_sensor(var_map);
    spdlog::info("  {}", sensor_map.at(name)->description());
  }

  spdlog::info("READING DATASETS");
  std::unordered_map<std::string, Dataset> datasets{};
  for (const auto & cfg : config.data_sources) {
    const auto data_source = cfg->create_data_source();
    for (auto & [name, dataset] : data_source->read()) {
      if (datasets.contains(name)) { throw std::runtime_error(fmt::format("Duplicate dataset name {}", name)); }
      datasets[name] = std::move(dataset);
      spdlog::info(
        "  {:<20}   type={:<2}   size={:>10}",
        name,
        datasets.at(name).index(),
        std::visit([](const auto & x) { return x.size(); }, datasets.at(name)));
    }
  }

  spdlog::info("CREATING RESIDUALS");
  std::vector<std::shared_ptr<Residual>> residuals;

  return {
    .variables = std::move(var_map),
    .sensors   = std::move(sensor_map),
    .residuals = std::move(residuals),
    .datasets  = std::move(datasets),
  };
}

}  // namespace smooth::calib
