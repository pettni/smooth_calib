// Copyright (C) 2023 Petter Nilsson. MIT License.

#include "smooth/calib/VAR2/traversal.hpp"

#include <stack>

#include <fmt/format.h>

namespace smooth::calib {

std::set<const VarBase *> collect_variables(const ExprBase * expr)
{
  return collect_variables(std::ranges::single_view{expr});
}

std::set<const VarBase *> collect_variables(std::span<const ExprBase * const> exprs)
{
  std::stack<const ExprBase *> q{};
  for (const auto * expr : exprs) { q.push(expr); }

  std::set<const VarBase *> vars;

  while (!q.empty()) {
    auto node = q.top();
    q.pop();

    if (node->type() == ExprType::VARIABLE) {
      vars.insert(static_cast<const VarBase *>(node));
    } else if (node->type() == ExprType::DERIVED) {
      for (const auto * ptr : node->static_deps()) { q.push(ptr); }
      for (const auto * ptr : node->dynamic_deps_all()) { q.push(ptr); }
    }
  }

  return vars;
}

enum class DFSVisit {
  FIRST,   // on first visit, add all static
  SECOND,  // on second visit, determine dynamic and add them
  THIRD,   // on third visit, take care of self
};

ValueMap recursive_evaluate(const ExprBase * expr) { return recursive_evaluate(std::ranges::single_view{expr}); }

ValueMap recursive_evaluate(std::span<const ExprBase * const> exprs)
{
  std::stack<std::pair<const ExprBase *, DFSVisit>> q;
  for (const auto * ptr : exprs) { q.push({ptr, DFSVisit::FIRST}); }

  ValueMap ys;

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
      for (const auto & x : node->static_deps()) { q.push({x, DFSVisit::FIRST}); }
      break;
    }
    case DFSVisit::SECOND: {
      // schedule third self visit
      q.push({node, DFSVisit::THIRD});
      // visit dynamic
      for (const auto & x : node->dynamic_deps(ys)) { q.push({x, DFSVisit::FIRST}); }
      break;
    }
    case DFSVisit::THIRD: {
      // update self
      node->update(ys);
      break;
    }
    }
  }
  // now us contains all values
  return ys;
}

}  // namespace smooth::calib
