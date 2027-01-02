// Copyright (C) 2027 Petter Nilsson. MIT License.

#include "smooth/calib/factor_window.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_set>

#include <smooth/optim.hpp>

#include "smooth/calib/algebra/traversal.hpp"

namespace smooth::calib {
namespace {
using Factors = std::vector<std::shared_ptr<const Residual>>;

void validate(const FactorGroup & group, const std::deque<FactorGroup> & current)
{
  if (group.factors.empty()) { throw std::invalid_argument("Expected a nonempty factor group"); }
  std::unordered_set<const Residual *> seen;
  for (const auto & live : current) {
    for (const auto & f : live.factors) seen.insert(f.get());
  }
  std::vector<const ExprBase *> exprs;
  for (const auto & f : group.factors) {
    if (!f || !seen.insert(f.get()).second) { throw std::invalid_argument("Missing or repeated factor"); }
    exprs.push_back(f.get());
  }
  auto variables = collect_variables(exprs);
  for (const auto & v : group.variables) {
    if (!variables.erase(v.variable())) { throw std::invalid_argument("Duplicate or foreign group variable"); }
  }
  for (const auto * v : variables) {
    if ((v->prior_std().array() > 0).any()) { throw std::invalid_argument("Missing active group variable"); }
  }
}

}  // namespace

double FactorWindow::append(FactorGroup group)
{
  validate(group, m_groups);
  const bool evict = m_limit && m_groups.size() == m_limit;
  Factors live;
  std::unordered_map<const VarBase *, RetainedVariable> bindings;
  for (const auto & binding : m_persistent) { bindings.try_emplace(binding.variable(), binding); }
  const auto add = [&](const FactorGroup & g) {
    live.insert(live.end(), g.factors.begin(), g.factors.end());
    for (const auto & v : g.variables) bindings.try_emplace(v.variable(), v);
  };
  for (std::size_t i = evict ? 1 : 0; i < m_groups.size(); ++i) { add(m_groups[i]); }
  add(group);

  auto prior      = m_prior;
  double constant = m_constant;
  if (evict) {
    Factors retiring = m_groups.front().factors;
    // A disconnected group that leaves no boundary need not re-center a
    // fully retained prior on a nonlinear manifold.
    const auto kept  = [&](const auto & v) { return bindings.contains(v.variable()); };
    const bool carry = prior && std::ranges::none_of(m_groups.front().variables, kept)
                    && std::ranges::all_of(prior->static_deps(), [&](const ExprBase * e) {
                         return bindings.contains(dynamic_cast<const VarBase *>(e));
                       });
    if (prior && !carry) { retiring.push_back(prior); }
    Problem outgoing(retiring);
    std::vector<RetainedVariable> boundary;
    const auto count = outgoing.variable_count();
    for (std::size_t i = 0; i < count; ++i) {
      const auto it = bindings.find(&outgoing.variable(i));
      if (it != bindings.end()) boundary.push_back(it->second);
    }
    auto result = marginalize(outgoing, m_state, boundary);
    if (!carry) { prior = std::move(result.prior); }
    constant += result.constant_squared_norm;
    if (!std::isfinite(constant)) { throw std::overflow_error("Window constant overflow"); }
  }

  if (prior) live.push_back(prior);
  Problem problem(live);
  auto x = problem.x0(m_state);
  if (smooth::dof(x) > 0) {
    if (!problem(x).allFinite()) { throw std::runtime_error("Nonfinite initial residual"); }
    const auto result = minimize(block_objective(problem), wrt(x), MinimizeOptions{.max_iter = 50});
    if (result.status == SolveResult::Status::MaxIters) { throw std::runtime_error("Window iteration limit reached"); }
  }
  const double norm = problem(x).stableNorm();
  if (!std::isfinite(norm)) { throw std::runtime_error("Nonfinite window cost"); }
  auto state = problem.snapshot(x);
  // A gauge direction can leave no informative prior. Preserve the last
  // estimate without manufacturing a measurement or keeping the old graph.
  for (const auto & v : m_persistent) {
    const auto * var  = v.variable();
    const auto * expr = dynamic_cast<const ExprBase *>(var);
    if (!state.m_values.contains(expr) && m_state.m_values.contains(expr)) {
      state.m_values.emplace(expr, m_state.m_values.at(expr));
      state.m_layout.emplace(var, m_state.m_layout.at(var));
    }
  }

  m_groups.push_back(std::move(group));
  if (evict) m_groups.pop_front();
  m_state    = std::move(state);
  m_prior    = std::move(prior);
  m_constant = constant;
  return norm;
}
}  // namespace smooth::calib
