// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/config.hpp"

#include <boost/hana/adapt_struct.hpp>
#include <spdlog/spdlog.h>

#include "smooth/calib/data/rosbag_source.hpp"
#include "smooth/calib/detail/yaml_impl.hpp"
#include "smooth/calib/residuals/measurements/acceleration.hpp"
#include "smooth/calib/residuals/measurements/landmark_pixel.hpp"
#include "smooth/calib/residuals/measurements/magnetic_field.hpp"
#include "smooth/calib/residuals/measurements/rate.hpp"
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
BOOST_HANA_ADAPT_STRUCT(smooth::calib::ThreeAxisSensor::IntrinsicsVariableConfig, bias, scaling, cross_sensitivity);

BOOST_HANA_ADAPT_STRUCT(smooth::calib::Accelerometer::Config, frame, clock, intrinsics);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::Camera::Config, frame, clock, intrinsics);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::Gyro::Config, frame, clock, intrinsics);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::Lidar::Config, frame, clock);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::Magnetometer::Config, frame, clock, inclination);

BOOST_HANA_ADAPT_STRUCT(smooth::calib::RosbagSource::Config, filename, datasets, t_beg, t_len);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::RosbagSource::Config::Dataset, name, topic, frame, reader);

BOOST_HANA_ADAPT_STRUCT(smooth::calib::Acceleration::Config, dataset, sensor, stdev, g);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::LandMarkPixel::Config, dataset, sensor, stdev_px, stdev_lm);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::MagneticField::Config, dataset, sensor, stdev);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::Rate::Config, dataset, sensor, stdev);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::NdtResidual::Config, dataset, sensor);

BOOST_HANA_ADAPT_STRUCT(
  smooth::calib::CalibrationProblem::Config, variables, sensors, data_sources, residuals /* , config */);

namespace smooth::calib {

void CalibrationProblem::Config::AddDefaultFactories()
{
  static bool called{false};
  if (!called) {
    // variables
    YamlIndustrialPark<VarBase::Config>::AddCastFactory<PinholeIntrinsicsVariableConfig>("!PinholeIntrinsics");
    YamlIndustrialPark<VarBase::Config>::AddCastFactory<SE3VariableConfig>("!SE3");
    YamlIndustrialPark<VarBase::Config>::AddCastFactory<ScalarVariableConfig>("!Scalar");
    YamlIndustrialPark<VarBase::Config>::AddCastFactory<ThreeAxisSensor::IntrinsicsVariableConfig>(
      "!ThreeAxisIntrinsics");

    // sensors
    YamlIndustrialPark<Sensor::Config>::AddCastFactory<Accelerometer::Config>("!Accelerometer");
    YamlIndustrialPark<Sensor::Config>::AddCastFactory<Camera::Config>("!Camera");
    YamlIndustrialPark<Sensor::Config>::AddCastFactory<Gyro::Config>("!Gyro");
    YamlIndustrialPark<Sensor::Config>::AddCastFactory<Lidar::Config>("!Lidar");
    YamlIndustrialPark<Sensor::Config>::AddCastFactory<Magnetometer::Config>("!Magnetometer");

    // data
    YamlIndustrialPark<DataSource::Config>::AddCastFactory<RosbagSource::Config>("!Rosbag");

    // residuals
    YamlIndustrialPark<Residual::Config>::AddCastFactory<Acceleration::Config>("!Acceleration");
    YamlIndustrialPark<Residual::Config>::AddCastFactory<LandMarkPixel::Config>("!LandmarkPixel");
    YamlIndustrialPark<Residual::Config>::AddCastFactory<MagneticField::Config>("!MagneticField");
    YamlIndustrialPark<Residual::Config>::AddCastFactory<Rate::Config>("!Rate");
    YamlIndustrialPark<Residual::Config>::AddCastFactory<NdtResidual::Config>("!Ndt");
  }
  called = true;
}

CalibrationProblem::Config CalibrationProblem::Config::FromYaml(const YAML::Node & yaml)
{
  return yaml.as<CalibrationProblem::Config>();
}

CalibrationProblem create_problem(const CalibrationProblem::Config & config)
{
  spdlog::info("CREATING VARIABLES");
  std::unordered_map<std::string, std::shared_ptr<VarBase>> variables{};
  for (const auto & [name, cfg] : config.variables) {
    variables[name] = cfg->create_variable();
    spdlog::info(
      "  {:<20}   dof={:<2}   addr={}",
      name,
      variables.at(name)->dof(),
      reinterpret_cast<void *>(variables.at(name).get()));
  }

  spdlog::info("CREATING SENSORS");
  std::unordered_map<std::string, std::shared_ptr<Sensor>> sensors{};
  for (const auto & [name, cfg] : config.sensors) {
    sensors[name] = cfg->create_sensor(variables);
    spdlog::info("  {}", sensors.at(name)->description());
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

  // find minimal time among samples
  std::chrono::nanoseconds t0{std::numeric_limits<int64_t>::max()};  // todo: underlying type
  for (const auto & [name, dataset] : datasets) {
    std::visit(
      [&t0](const auto & x) {
        for (const auto & sample : x) { t0 = std::min(t0, sample.t_S); }
      },
      dataset);
  }

  spdlog::info("CREATING RESIDUALS");
  std::vector<std::shared_ptr<Residual>> residuals;
  for (const auto & cfg : config.residuals) {
    auto new_residuals = cfg->create_residuals(t0, datasets, sensors);
    spdlog::info("  created {} new residuals", new_residuals.size());
    std::move(new_residuals.begin(), new_residuals.end(), std::back_inserter(residuals));
  }

  return {
    .variables = std::move(variables),
    .sensors   = std::move(sensors),
    .residuals = std::move(residuals),
    .datasets  = std::move(datasets),
  };
}

}  // namespace smooth::calib
