// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/sensors/camera.hpp"

#include "ezconfig/include/ezconfig/yaml.hpp"
#include "ezconfig/include/ezconfig/yaml_types/hana.hpp"

namespace smooth::calib {

Camera::Camera(const Camera::Config & config, const FactoryArg & args) : Sensor(config.base, args)
{
  if (!args.exprs.contains(config.camera_matrix)) {
    throw std::runtime_error(fmt::format(
      "Camera '{}': could not find 'camera_matrix' expression '{}'", config.base.name, config.camera_matrix));
  }
  if (!args.exprs.contains(config.distortion)) {
    throw std::runtime_error(
      fmt::format("Camera '{}': could not find 'distortion' expression '{}'", config.base.name, config.distortion));
  }

  camera_matrix_ = std::dynamic_pointer_cast<Expr<Vec4d>>(args.exprs.at(config.camera_matrix));
  distortion_    = std::dynamic_pointer_cast<Expr<Vec5d>>(args.exprs.at(config.distortion));

  if (camera_matrix_ == nullptr) {
    throw std::runtime_error(
      fmt::format("Camera '{}': 'camera_matrix' wrong type, expected Vec4", config.base.name, config.distortion));
  }

  if (distortion_ == nullptr) {
    throw std::runtime_error(
      fmt::format("Camera '{}': 'distortion' wrong type, expected Vec5", config.base.name, config.distortion));
  }
}

}  // namespace smooth::calib

CALIB_SENSOR_REGISTER("!camera", smooth::calib::Camera, smooth::calib::Camera::Config);
