// Copyright (C) 2027 Petter Nilsson. MIT License.

#pragma once

#include "algebra/exprs/var.hpp"
#include "problem.hpp"

namespace smooth::calib {

/// Owns a retained variable and its typed right-log Jacobian.
class RetainedVariable
{
public:
  template<LieGroup X>
  RetainedVariable(std::shared_ptr<const Var<X>> variable)
      : m_var(std::move(variable)), m_jacobian([](const VecXd & e) -> MatXd { return dr_expinv<X>(e); })
  {
    if (!m_var) { throw std::invalid_argument("Missing retained variable"); }
  }

  template<LieGroup X>
  RetainedVariable(std::shared_ptr<Var<X>> variable)
      : RetainedVariable(std::shared_ptr<const Var<X>>(std::move(variable)))
  {}

  const VarBase * variable() const { return m_var.get(); }
  MatXd jacobian(const VecXd & e) const { return m_jacobian(e); }

private:
  std::shared_ptr<const VarBase> m_var;
  MatXd (*m_jacobian)(const VecXd &);
};

struct Marginalization
{
  /// Null when no informative rows remain.
  std::shared_ptr<Residual> prior;
  /// Add to the squared norm for reporting only. Does not affect optimization.
  double constant_squared_norm;
  Eigen::Index eliminated_rank;
};

/// Project out all active coordinates except those explicitly retained.
/// absorbed contains only retiring factors and any previous prior, each once.
/// point must be a snapshot of a solution on the same live variable objects.
/// Keep coordinate masks unchanged. The resulting prior owns its retained variables
/// and stores a frozen linearization. No damping or robust weights are applied.
/// rank_tolerance is relative to column norms before projection.
Marginalization marginalize(
  Problem & absorbed,
  const Problem::State & point,
  const std::vector<RetainedVariable> & retained,
  double rank_tolerance = 1e-11);

}  // namespace smooth::calib
