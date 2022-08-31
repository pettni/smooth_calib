// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/config.hpp"

#include <boost/hana/adapt_struct.hpp>

#include "smooth/calib/data/rosbag_source.hpp"
#include "smooth/calib/detail/yaml_impl.hpp"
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

BOOST_HANA_ADAPT_STRUCT(smooth::calib::ResidualConfig, type, dataset, sensor);

BOOST_HANA_ADAPT_STRUCT(smooth::calib::CalibrationConfig, variables, sensors, data_sources, residuals /* , config */);

template<>
struct YAML::variant_type_names<smooth::calib::VariableConfig>
{
  inline static const std::unordered_map<std::string, smooth::calib::VariableConfig> value{
    {"!PinholeIntrinsicsVariableConfig", smooth::calib::PinholeIntrinsicsVariableConfig{}},
    {"!SE3VariableConfig", smooth::calib::SE3VariableConfig{}},
    {"!ScalarVariableConfig", smooth::calib::ScalarVariableConfig{}},
    {"!ThreeAxisIntrinsicsVariableConfig", smooth::calib::ThreeAxisIntrinsicsVariableConfig{}},
  };
};

template<>
struct YAML::variant_type_names<smooth::calib::SensorConfig>
{
  inline static const std::unordered_map<std::string, smooth::calib::SensorConfig> value{
    {"!AccelerometerConfig", smooth::calib::AccelerometerConfig{}},
    {"!CameraConfig", smooth::calib::CameraConfig{}},
    {"!GyroConfig", smooth::calib::GyroConfig{}},
    {"!LidarConfig", smooth::calib::LidarConfig{}},
    {"!MagnetometerConfig", smooth::calib::MagnetometerConfig{}},
  };
};

template<>
struct YAML::variant_type_names<smooth::calib::DataSourceConfig>
{
  inline static const std::unordered_map<std::string, smooth::calib::DataSourceConfig> value{
    {"!RosbagSourceConfig", smooth::calib::RosbagSource::Config{}},
  };
};

namespace smooth::calib {

CalibrationConfig CalibrationConfig::Create(const YAML::Node & yaml) { return yaml.as<CalibrationConfig>(); }

}  // namespace smooth::calib
