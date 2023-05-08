// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include <set>
#include <stack>

#include <fmt/format.h>

#include "expr.hpp"
#include "var.hpp"

namespace smooth::calib {

enum class DFSVisit {
  FIRST,   // on first visit, add all static
  SECOND,  // on second visit, determine dynamic and add them
  THIRD,   // on third visit, take care of self
};

/**
 * @brief Extract all Variables in expression graph.
 *
 * TODO: should have multiple roots
 */
std::set<const VarBase *> collect_variables(const ExprBase * root)
{
  std::stack<const ExprBase *> q{{root}};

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

/**
 * @brief Recursively evaluate expressions.
 *
 * TODO: should have multiple roots
 * TODO: ys should contain variable values and get passed in.
 * TODO: also pass in optional DerivativeMap that is updated in place.
 *
 * TODO (efficiency): Remember visited nodes to prevent re-visits.
 */
ValueMap recursive_evaluate(const ExprBase * root)
{
  std::stack<std::pair<const ExprBase *, DFSVisit>> q{{{root, DFSVisit::FIRST}}};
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

template<typename X>
X recursive_evaluate(std::shared_ptr<const Expr<X>> expr)
{
  const auto vm = recursive_evaluate(expr.get());
  return std::any_cast<const X &>(vm.at(expr.get()));
}

template<typename X>
X recursive_evaluate(std::shared_ptr<Expr<X>> expr)
{
  const auto vm = recursive_evaluate(expr.get());
  return std::any_cast<const X &>(vm.at(expr.get()));
}

}  // namespace smooth::calib
