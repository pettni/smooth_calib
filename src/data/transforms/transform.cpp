// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/data/transforms/transform.hpp"

#include <ezconfig/yaml.hpp>

namespace smooth::calib {

Transform::~Transform() = default;

}  // namespace smooth::calib

EZ_YAML_DEFINE(smooth::calib::Transform);
