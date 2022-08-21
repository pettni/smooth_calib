#include "smooth/calib/config.hpp"

#include <boost/hana.hpp>
#include <yaml-cpp/yaml.h>

#include "smooth/calib/data_sources/rosbag_source.hpp"
#include "smooth/calib/detail/yaml_impl.hpp"
#include "smooth/calib/yaml.hpp"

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

// clang-format off
BOOST_HANA_ADAPT_STRUCT(smooth::calib::AccelerometerConfig, frame, clock, intrinsics);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::CameraConfig, frame, clock, intrinsics);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::GyroConfig, frame, clock, intrinsics);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::LidarConfig, frame, clock);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::MagnetometerConfig, frame, clock, inclination);
// clang-format on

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

// clang-format off
BOOST_HANA_ADAPT_STRUCT(smooth::calib::RosbagSource::Config::Topic, topic_name, topic_type, sensor_name);
BOOST_HANA_ADAPT_STRUCT(smooth::calib::RosbagSource::Config, filename, topics, t_beg, t_len);
// clang-format on

template<>
struct YAML::variant_type_names<smooth::calib::DataSourceConfig>
{
  inline static const std::unordered_map<std::string, smooth::calib::DataSourceConfig> value{
    {"!RosbagSourceConfig", smooth::calib::RosbagSource::Config{}},
  };
};

template bool YAML::convert<smooth::calib::RosbagSource::Config>::decode(
  const Node &, smooth::calib::RosbagSource::Config &);

// BOOAT_HANA_ADAPT_STRUCT(smooth::calib::CalibrationConfig, variables, sensors, data_sources);

namespace smooth::calib {

CalibrationConfig CalibrationConfig::Create(const YAML::Node & yaml)
{
  CalibrationConfig ret{};

  for (const auto & node : yaml["variables"]) {
    ret.variables[node.first.as<std::string>()] = node.second.as<VariableConfig>();
  }

  for (const auto & node : yaml["sensors"]) {
    ret.sensors[node.first.as<std::string>()] = node.second.as<SensorConfig>();
  }

  for (const auto & node : yaml["data_sources"]) {
    ret.data_sources.push_back(node.as<DataSourceConfig>());
  }

  return ret;
}

}  // namespace smooth::calib
