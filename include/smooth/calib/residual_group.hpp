#pragma once

#include <optional>

#include "variable_manager.hpp"

namespace smooth::calib {

class ResidualGroup
{
public:
  virtual ~ResidualGroup();

  /**
   * @brief Description of group variable.
   */
  virtual VarPriorVariant var() const;

protected:
  ResidualGroup();
};

}  // namespace smooth::calib
