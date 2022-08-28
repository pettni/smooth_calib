#include "smooth/calib/config.hpp"

#include <yaml-cpp/yaml.h>

#include "smooth/calib/data_sources/rosbag_source.hpp"
#include "smooth/calib/detail/config_impl.hpp"
#include "smooth/calib/yaml.hpp"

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

  for (const auto & node : yaml["data_sources"]) { ret.data_sources.push_back(node.as<DataSourceConfig>()); }

  return ret;
}

}  // namespace smooth::calib
