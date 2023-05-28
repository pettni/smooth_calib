// Copyright (C) 2023 Petter Nilsson. MIT License.

#include "smooth/calib/VAR2/traversal.hpp"

#include <stack>

#include <fmt/format.h>

namespace smooth::calib {

std::set<const VarBase *> collect_variables(std::span<const ExprBase * const> exprs)
{
  std::stack<const ExprBase *> q{};
  for (const auto * expr : exprs) { q.push(expr); }

  std::set<const VarBase *> vars;

  while (!q.empty()) {
    auto node = q.top();
    q.pop();

    if (node->type() == ExprType::VARIABLE) {
      auto * varptr = dynamic_cast<const VarBase *>(node);
      assert(varptr != nullptr);
      vars.insert(varptr);
    } else if (node->type() == ExprType::DERIVED) {
      for (const auto * ptr : node->static_deps()) { q.push(ptr); }
      for (const auto * ptr : node->dynamic_deps_all()) { q.push(ptr); }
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
    dys_das[exprptr] = {{varptr, Eigen::MatrixXd::Identity(exprptr->dof(), exprptr->dof())}};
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
  std::stack<std::pair<const ExprBase *, DFSVisit>> q;
  for (const auto * ptr : exprs) { q.push({ptr, DFSVisit::FIRST}); }

  // traverse all
  while (!q.empty()) {
    auto [node, visit] = q.top();
    q.pop();

    fmt::print("Visit #{} @ {}\n", static_cast<int>(visit) + 1, node->name());

    switch (visit) {
    case DFSVisit::FIRST: {
      // schedule second self visit
      q.push({node, DFSVisit::SECOND});
      // visit static
      for (const auto & x : node->static_deps()) {
        if (x->type() != ExprType::VARIABLE) { q.push({x, DFSVisit::FIRST}); }
      }
      break;
    }
    case DFSVisit::SECOND: {
      // schedule third self visit
      q.push({node, DFSVisit::THIRD});
      // visit dynamic
      for (const auto & x : node->dynamic_deps(ys)) {
        if (x->type() != ExprType::VARIABLE) { q.push({x, DFSVisit::FIRST}); }
      }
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
