// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <memory>

#include "residual.hpp"

namespace smooth::calib {

class PriorResidual : public Residual
{
  PriorResidual(std::shared_ptr<const VarBase> var, const Eigen::MatrixXd & sqrt_inf);

  std::size_t n_y() const override;
  std::vector<const VarBase *> variables() const override;
  Eigen::VectorXd operator()(const VariableManager & vm) const override;
  std::vector<JacobianBlock> Jblocks(const VariableManager & vm) const override;

private:
  std::shared_ptr<const VarBase> m_var;
  Eigen::MatrixXd m_sqrt_inf;
};

}  // namespace smooth::calib
