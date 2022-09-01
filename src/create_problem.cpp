#include "smooth/calib/create_problem.hpp"

namespace smooth::calib {

ProblemCreator::create(const YAML::Node & yaml) {

  auto variables = m_variable_park.create_map(yaml["variables"]);

  auto sensors = m_sensor_park.create_map(yaml["sensors"]);

}

}  // namespace smooth::calib
