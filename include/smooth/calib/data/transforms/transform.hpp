#pragma once

#include "../data_source.hpp"

namespace smooth::calib {

class Transform
{
public:
  virtual ~Transform();

  virtual void apply(Dataset & dataset) const = 0;
};

}  // namespace smooth::calib
