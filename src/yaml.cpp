// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/yaml.hpp"

#include <Eigen/Geometry>
#include <smooth/se3.hpp>
#include <yaml-cpp/yaml.h>

namespace YAML {

bool convert<smooth::SE3d>::decode(const Node & yaml, smooth::SE3d & obj)
{
  obj.r3().x()         = yaml["x"].as<double>();
  obj.r3().y()         = yaml["y"].as<double>();
  obj.r3().z()         = yaml["z"].as<double>();
  obj.so3().quat().w() = yaml["qw"].as<double>();
  obj.so3().quat().x() = yaml["qx"].as<double>();
  obj.so3().quat().y() = yaml["qy"].as<double>();
  obj.so3().quat().z() = yaml["qz"].as<double>();

  return true;
}

bool convert<Eigen::VectorXd>::decode(const Node & yaml, Eigen::VectorXd & obj)
{
  const auto data = yaml.as<std::vector<double>>();
  obj             = Eigen::Map<const Eigen::VectorXd>(data.data(), static_cast<Eigen::Index>(data.size()));
  return true;
}

bool convert<Eigen::Quaterniond>::decode(const Node & yaml, Eigen::Quaterniond & obj)
{
  obj.x() = yaml["qx"].as<double>();
  obj.y() = yaml["qy"].as<double>();
  obj.z() = yaml["qz"].as<double>();
  obj.w() = yaml["qw"].as<double>();
  return true;
}

bool convert<std::filesystem::path>::decode(const Node & yaml, std::filesystem::path & obj)
{
  obj = yaml.as<std::string>();
  return true;
}

}  // namespace YAML
