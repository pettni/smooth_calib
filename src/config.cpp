// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/config.hpp"

#include <boost/hana/adapt_struct.hpp>
#include <spdlog/spdlog.h>

#include "smooth/calib/data/rosbag_source.hpp"
#include "smooth/calib/data/transforms/frame.hpp"
#include "smooth/calib/data/transforms/smoothen.hpp"
#include "smooth/calib/data/transforms/subsample.hpp"
#include "smooth/calib/detail/yaml_impl.hpp"
#include "smooth/calib/industrial_park.hpp"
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
BOOST_HANA_ADAPT_STRUCT(smooth::calib::SE3VariableConfig, prior, stdev);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::ScalarVariableConfig, prior, stdev);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::ThreeAxisSensor::IntrinsicsVariableConfig, bias, scaling, cross_sensitivity);

BOOST_HANA_ADAPT_STRUCT(smooth::calib::Accelerometer::Config, frame, clock, intrinsics);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::Camera::Config, frame, clock, intrinsics);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::Gyro::Config, frame, clock, intrinsics);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::Lidar::Config, frame, clock);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::Magnetometer::Config, frame, clock, inclination);

BOOST_HANA_ADAPT_STRUCT(smooth::calib::RosbagSource::Config, filename, datasets, t_beg, t_len);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::RosbagSource::Config::Dataset, name, topic, frame, reader);

BOOST_HANA_ADAPT_STRUCT(smooth::calib::Frame::Config, T_left, T_right);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::Subsample::Config, type, dt, k);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::Smoothen::Config, k, n);

BOOST_HANA_ADAPT_STRUCT(smooth::calib::Acceleration::Config, dataset, sensor, stdev, g);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::LandMarkPixel::Config, dataset, sensor, stdev_px, stdev_lm);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::MagneticField::Config, dataset, sensor, stdev);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::Rate::Config, dataset, sensor, stdev);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::NdtResidual::Config, dataset, sensor);

BOOST_HANA_ADAPT_STRUCT(smooth::calib::TransformConfig, input, output, transform);

BOOST_HANA_ADAPT_STRUCT(
  smooth::calib::CalibrationProblem::Config, variables, sensors, data_sources, transforms, residuals /* , config */);

namespace smooth::calib {

void CalibrationProblem::Config::AddDefaultFactories()
{
  static bool called{false};
  if (!called) {
    // variables
    YamlIndustrialPark<VarBase>::AddFactory<Var<VecXd>>("!PinholeIntrinsics", [](const YAML::Node & yaml) {
      const auto cfg = yaml.as<PinholeIntrinsicsVariableConfig>();
      Eigen::VectorXd prior(9), stdev(9);
      prior << cfg.camera_matrix.prior, cfg.distortion.prior;
      stdev << cfg.camera_matrix.stdev, cfg.distortion.stdev;
      return Var<VecXd>(prior, stdev);
    });
    YamlIndustrialPark<VarBase>::AddFactory<Var<SE3d>>("!SE3", [](const YAML::Node & yaml) {
      const auto cfg = yaml.as<SE3VariableConfig>();
      return Var<SE3d>(cfg.prior, cfg.stdev);
    });
    YamlIndustrialPark<VarBase>::AddFactory<Var<double>>("!Scalar", [](const YAML::Node & yaml) {
      const auto cfg = yaml.as<ScalarVariableConfig>();
      return Var<double>(cfg.prior, VecXd{{cfg.stdev}});
    });
    YamlIndustrialPark<VarBase>::AddFactory<Var<VecXd>>("!ThreeAxisIntrinsics", [](const YAML::Node & yaml) {
      const auto cfg = yaml.as<ThreeAxisSensor::IntrinsicsVariableConfig>();
      Eigen::VectorXd prior(12), stdev(12);
      ThreeAxisSensor::Bias(prior)             = cfg.bias.prior;
      ThreeAxisSensor::Scaling(prior)          = cfg.scaling.prior;
      ThreeAxisSensor::CrossSensitivity(prior) = cfg.cross_sensitivity.prior;
      ThreeAxisSensor::Bias(stdev)             = cfg.bias.stdev;
      ThreeAxisSensor::Scaling(stdev)          = cfg.scaling.stdev;
      ThreeAxisSensor::CrossSensitivity(stdev) = cfg.cross_sensitivity.stdev;
      return Var<VecXd>(prior, stdev);
    });

    // sensors
    YamlIndustrialPark<Sensor::Config>::AddCastFactory<Accelerometer::Config>("!Accelerometer");
    YamlIndustrialPark<Sensor::Config>::AddCastFactory<Camera::Config>("!Camera");
    YamlIndustrialPark<Sensor::Config>::AddCastFactory<Gyro::Config>("!Gyro");
    YamlIndustrialPark<Sensor::Config>::AddCastFactory<Lidar::Config>("!Lidar");
    YamlIndustrialPark<Sensor::Config>::AddCastFactory<Magnetometer::Config>("!Magnetometer");

    // data
    YamlIndustrialPark<DataSource>::AddConfigFactory<RosbagSource::Config, RosbagSource>("!Rosbag");

    // transforms
    YamlIndustrialPark<Transform>::AddConfigFactory<Frame::Config, Frame>("!Frame");
    YamlIndustrialPark<Transform>::AddConfigFactory<Subsample::Config, Subsample>("!Subsample");
    YamlIndustrialPark<Transform>::AddConfigFactory<Smoothen::Config, Smoothen>("!Smoothen");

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
  spdlog::info("VARIABLES");
  auto variables = config.variables;
  for (const auto & [name, variable] : variables) {
    spdlog::info("  {:<20}   dof={:<2}   addr={}", name, variable->dof(), reinterpret_cast<void *>(variable.get()));
  }

  spdlog::info("CREATING SENSORS");
  std::unordered_map<std::string, std::shared_ptr<Sensor>> sensors{};
  for (const auto & [name, cfg] : config.sensors) {
    sensors[name] = cfg->create_sensor(variables);
    spdlog::info("  {}", sensors.at(name)->description());
  }

  spdlog::info("READING DATASETS");
  std::unordered_map<std::string, Dataset> datasets{};
  for (const auto & data_source : config.data_sources) {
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

  spdlog::info("TRANSFORMING DATASETS");
  for (auto i = 0u; const auto & [input, output, transform] : config.transforms) {
    spdlog::info("  Applying transform {}: {}->{}", i++, input, output);
    datasets[output] = transform->apply(datasets.at(input));
  }

  // find minimal time among samples
  std::chrono::nanoseconds t0{std::numeric_limits<std::chrono::nanoseconds::rep>::max()};  // todo: underlying type
  for (const auto & [name, dataset] : datasets) {
    std::visit(
      [&t0](const auto & x) {
        for (const auto & sample : x) { t0 = std::min(t0, sample.t_S); }
      },
      dataset);
  }

  spdlog::info("CREATING RESIDUALS WITH T0={}ns", t0.count());
  std::vector<std::shared_ptr<Residual>> residuals;
  for (const auto & cfg : config.residuals) {
    auto new_residuals = cfg->create_residuals(t0, datasets, sensors);
    spdlog::info("  created {} new residuals", new_residuals.size());
    std::move(new_residuals.begin(), new_residuals.end(), std::back_inserter(residuals));
  }

  return {
    .variables = std::move(variables),
    .sensors   = std::move(sensors),
    .datasets  = std::move(datasets),
    .residuals = std::move(residuals),
  };
}

}  // namespace smooth::calib
