// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <boost/hana.hpp>

#include "../config.hpp"
#include "smooth/calib/data/rosbag_source.hpp"
#include "smooth/calib/detail/yaml_impl.hpp"

// clang-format off
BOOST_HANA_ADAPT_STRUCT(smooth::calib::SE3VariableConfig, prior, stdev, parent);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::RnVariableConfig<1>, prior, stdev);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::RnVariableConfig<2>, prior, stdev);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::RnVariableConfig<3>, prior, stdev);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::RnVariableConfig<4>, prior, stdev);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::RnVariableConfig<5>, prior, stdev);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::RnVariableConfig<6>, prior, stdev);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::ThreeAxisIntrinsicsVariableConfig, bias, scaling, cross_sensitivity);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::PinholeIntrinsicsVariableConfig, camera_matrix, distortion);
// clang-format on

// clang-format off
BOOST_HANA_ADAPT_STRUCT(smooth::calib::AccelerometerConfig, frame, clock, intrinsics);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::CameraConfig, frame, clock, intrinsics);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::GyroConfig, frame, clock, intrinsics);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::LidarConfig, frame, clock);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::MagnetometerConfig, frame, clock, inclination);
// clang-format on

// clang-format off
BOOST_HANA_ADAPT_STRUCT(smooth::calib::RosbagSource::Config::Dataset, name, topic, frame, extractor);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::RosbagSource::Config, filename, datasets, t_beg, t_len);
// clang-format on

template<>
struct YAML::variant_type_names<smooth::calib::VariableConfig>
{
  inline static const std::unordered_map<std::string, smooth::calib::VariableConfig> value{
    {"!PinholeIntrinsicsVariableConfig", smooth::calib::PinholeIntrinsicsVariableConfig{}},
    {"!R1VariableConfig", smooth::calib::RnVariableConfig<1>{}},
    {"!SE3VariableConfig", smooth::calib::SE3VariableConfig{}},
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
