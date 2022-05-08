// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/sensors/camera.hpp"

namespace smooth::calib {

Camera::Camera(std::string name) : Sensor(std::move(name), 9) {
  Fx(intr()->prior_val()) = 1.;
  Fy(intr()->prior_val()) = 1.;
}

}  // namespace smooth::calib
