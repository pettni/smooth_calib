// Copyright (C) 2027 Petter Nilsson. MIT License.

#pragma once

#include <deque>

#include "marginalization.hpp"

namespace smooth::calib {

/// One ordered group of factors. List each active variable used by the group
/// once, including all possible spline support. Fixed variables can be omitted.
struct FactorGroup
{
  std::vector<std::shared_ptr<const Residual>> factors;
  std::vector<RetainedVariable> variables;
};

/// Nonlinear least squares over the most recent groups. A zero limit keeps all
/// history. Groups determine the lag. The caller assigns timestamps to groups.
///
/// Variables must stay present in consecutive windows while their information
/// is needed. Reintroducing a retired variable starts a new estimate. Keep
/// coordinate masks and measurements immutable, and submit each factor once.
class FactorWindow
{
public:
  /// Persistent variables keep their last estimates and any surviving
  /// information across gaps in observations.
  explicit FactorWindow(std::size_t limit = 0, std::vector<RetainedVariable> persistent = {})
      : m_limit(limit), m_persistent(std::move(persistent))
  {}
  FactorWindow(const FactorWindow &)             = delete;
  FactorWindow & operator=(const FactorWindow &) = delete;

  /// Solve the updated graph. Throws on invalid input or failure, leaving the
  /// last successful estimate intact. Returns the active residual norm.
  double append(FactorGroup group);

  /// Variable entries only, valid until the next successful append.
  const ValueMap & values() const & { return m_state.values(); }
  const ValueMap & values() const && = delete;
  std::size_t size() const { return m_groups.size(); }
  /// Sum of constant squared residuals removed during marginalization.
  double constant_squared_norm() const { return m_constant; }

private:
  std::size_t m_limit;
  std::deque<FactorGroup> m_groups;
  std::shared_ptr<const Residual> m_prior;
  Problem::State m_state;
  std::vector<RetainedVariable> m_persistent;
  double m_constant = 0;
};

}  // namespace smooth::calib
