// Copyright (C) 2023 Petter Nilsson. MIT License.

#include "smooth/calib/VAR2/traversal.hpp"

#include <stack>

#include <fmt/format.h>

namespace smooth::calib {

std::set<const VarBase *> collect_variables(std::span<const ExprBase * const> exprs)
{
  std::stack<const ExprBase *> stack{};
  std::set<const ExprBase *> visited;  // track nodes that are visited

  for (const auto * expr : exprs) { stack.push(expr); }

  std::set<const VarBase *> vars;

  while (!stack.empty()) {
    auto node = stack.top();
    stack.pop();

    if (visited.contains(node)) { continue; }
    visited.insert(node);

    auto varptr = dynamic_cast<const VarBase *>(node);
    if (varptr != nullptr) {
      vars.insert(varptr);
    } else {
      for (const auto * ptr : node->static_deps()) { stack.push(ptr); }
      for (const auto * ptr : node->dynamic_deps_all()) { stack.push(ptr); }
    }
  }

  return vars;
}

std::set<const VarBase *> collect_variables(const ExprBase * expr)
{
  return collect_variables(std::ranges::single_view{expr});
}

std::pair<ValueMap, DerivativeMap> initialize_variables(std::set<const VarBase *> vars)
{
  ValueMap ys;
  DerivativeMap dys_das;
  for (const auto * varptr : vars) {
    auto exprptr     = dynamic_cast<const ExprBase *>(varptr);
    ys[exprptr]      = varptr->prior_val_any();
    dys_das[exprptr] = {{varptr, Eigen::MatrixXd::Identity(varptr->dof(), varptr->dof())}};
  }
  return {std::move(ys), std::move(dys_das)};
}

enum class DFSVisit {
  FIRST,   // on first visit, add all static
  SECOND,  // on second visit, determine dynamic and add them
  THIRD,   // on third visit, take care of self
};

void recursive_evaluate(ValueMap & ys, MaybeRef<DerivativeMap> dys_das, std::span<const ExprBase * const> exprs)
{
  std::stack<std::pair<const ExprBase *, DFSVisit>> stack;  // DFS stack
  std::set<const ExprBase *> visited;                       // track nodes that are visited

  for (const auto * ptr : exprs) { stack.push({ptr, DFSVisit::FIRST}); }

  while (!stack.empty()) {
    auto [node, visit] = stack.top();
    stack.pop();

    switch (visit) {
    case DFSVisit::FIRST: {
      if (visited.contains(node)) { continue; }

      visited.insert(node);

      // skip if it's a variable
      if (dynamic_cast<const VarBase *>(node) != nullptr) { continue; }

      // schedule second self visit
      stack.push({node, DFSVisit::SECOND});
      // visit static
      for (const auto & x : node->static_deps()) { stack.push({x, DFSVisit::FIRST}); }
      break;
    }
    case DFSVisit::SECOND: {
      // schedule third self visit
      stack.push({node, DFSVisit::THIRD});
      // visit dynamic
      for (const auto & x : node->dynamic_deps(ys)) { stack.push({x, DFSVisit::FIRST}); }
      break;
    }
    case DFSVisit::THIRD: {
      // update self
      node->update(ys, dys_das);
      break;
    }
    }
  }
}

void recursive_evaluate(ValueMap & ys, MaybeRef<DerivativeMap> dys_das, const ExprBase * expr)
{
  return recursive_evaluate(ys, dys_das, std::ranges::single_view{expr});
}

std::pair<ValueMap, DerivativeMap> recursive_evaluate(std::span<const ExprBase * const> exprs)
{
  auto vars          = collect_variables(exprs);
  auto [ys, dys_das] = initialize_variables(vars);
  recursive_evaluate(ys, dys_das, exprs);
  return {ys, dys_das};
}

std::pair<ValueMap, DerivativeMap> recursive_evaluate(const ExprBase * expr)
{
  return recursive_evaluate(std::ranges::single_view{expr});
}

}  // namespace smooth::calib
