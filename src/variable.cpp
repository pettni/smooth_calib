// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/variable.hpp"

namespace smooth::calib {

std::shared_ptr<VarBase> ScalarVariableConfig::create_variable() const
{
  return Var<double>::Create(prior, Eigen::VectorXd{{stdev}});
}

std::shared_ptr<VarBase> SE3VariableConfig::create_variable() const
{
  if (parent.has_value()) { throw std::invalid_argument("parent frames not implemented..."); }

  return Var<SE3d>::Create(prior, stdev);
}

}  // namespace smooth::calib
