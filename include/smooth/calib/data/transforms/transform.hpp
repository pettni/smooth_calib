// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <ezconfig/yaml_fwd.hpp>

#include "../data_source.hpp"

namespace smooth::calib {

class Transform
{
public:
  virtual ~Transform();

  virtual Dataset apply(const Dataset & dataset) const = 0;
};

}  // namespace smooth::calib

EZ_YAML_DECLARE(smooth::calib::Transform);
