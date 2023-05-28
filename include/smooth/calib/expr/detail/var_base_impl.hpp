// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include "../var_base.hpp"

namespace smooth::calib {

template<LieGroup X>
class Var;

template<LieGroup X>
const X & VarBase::prior_val() const
{
  return static_cast<const Var<X> *>(this)->prior_val();
}

template<LieGroup X>
X & VarBase::prior_val()
{
  return static_cast<Var<X> *>(this)->prior_val();
}

}  // namespace smooth::calib
