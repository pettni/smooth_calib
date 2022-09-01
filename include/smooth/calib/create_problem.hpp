#pragma once

#include "industrial_park.hpp"
#include "smooth/calib/residuals/residual.hpp"

namespace smooth::calib {

Var<SE3d> var_se3_factory(const YAML::Node & yaml)
{
  const auto cfg = yaml.as<SE3VariableConfig>();
  return Var<SE3d>{cfg.prior, cfg.stdev};
}

class ProblemCreator
{
  void create(const CalibrationConfig & config);

  void add_variable_factory(std::string_view tag, auto && f)
  {
    m_variable_park.add_factory(tag, std::forward<decltype(f)>(f));
  }

  void add_sensor_factory(std::string_view tag, auto && f)
  {
    m_sensor_park.add_factory(tag, std::forward<decltype(f)>(f));
  }

  void add_datasource_factory(std::string_view tag, auto && f)
  {
    m_datasource_park.add_factory(tag, std::forward<decltype(f)>(f));
  }

private:
  YamlIndustrialPark<Residual> m_variable_park{};
  YamlIndustrialPark<Sensor> m_sensor_park{};
  YamlIndustrialPark<DataSource> m_datasource_park{};
};

}  // namespace smooth::calib
