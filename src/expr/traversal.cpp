// Copyright (C) 2023 Petter Nilsson. MIT License.

#include "smooth/calib/expr/traversal.hpp"

#include <stack>

#include <fmt/format.h>
#include <graphviz/cgraph.h>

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

std::any evaluate(const ExprBase & expr, MaybeRef<ValueMap> ys)
{
  if (ys.has_value()) {
    recursive_evaluate(ys.value().get(), std::nullopt, std::views::single(&expr));
    return ys.value().get().at(&expr);
  } else {
    auto vars            = collect_variables(std::views::single(&expr));
    auto [ys_n, dys_das] = initialize_variables(vars);
    recursive_evaluate(ys_n, std::nullopt, std::views::single(&expr));
    return ys_n.at(&expr);
  }
}

std::pair<std::any, Der> evaluate_der(const ExprBase & expr, MaybeRef<ValueMap> ys)
{
  auto vars = collect_variables(std::views::single(&expr));
  if (ys.has_value()) {
    DerivativeMap dys_das;
    for (const auto * varptr : vars) {
      auto exprptr     = dynamic_cast<const ExprBase *>(varptr);
      dys_das[exprptr] = {{varptr, Eigen::MatrixXd::Identity(varptr->dof(), varptr->dof())}};
    }
    recursive_evaluate(ys.value().get(), dys_das, std::views::single(&expr));
    return {ys.value().get().at(&expr), dys_das.at(&expr)};
  } else {
    auto [ys_n, dys_das] = initialize_variables(vars);
    recursive_evaluate(ys_n, dys_das, std::views::single(&expr));
    return {ys_n.at(&expr), dys_das.at(&expr)};
  }
}

std::string render_graph(std::span<const ExprBase * const> exprs, MaybeRef<const ValueMap> ys)
{
  char graph_name[] = "g";

  char sta_edge_name[] = "sta";
  char dyn_edge_name[] = "dyn";

  Agraph_t * g = agopen(graph_name, Agdirected, NULL);

  std::stack<std::pair<const ExprBase *, DFSVisit>> stack;  // DFS stack
  std::unordered_map<const ExprBase *, Agnode_t *> nodes;   // track nodes that are visited

  for (const auto * ptr : exprs) { stack.push({ptr, DFSVisit::FIRST}); }

  while (!stack.empty()) {
    auto [node, visit] = stack.top();
    stack.pop();

    switch (visit) {
    case DFSVisit::FIRST: {
      // first visit: add nodes
      if (nodes.contains(node)) { continue; }

      auto name   = node->name();
      nodes[node] = agnode(g, name.data(), 1);

      // schedule second self visit
      stack.push({node, DFSVisit::SECOND});

      // visit dependents
      for (const auto & x : node->static_deps()) { stack.push({x, DFSVisit::FIRST}); }
      if (ys.has_value()) {
        for (const auto & x : node->dynamic_deps(*ys)) { stack.push({x, DFSVisit::FIRST}); }
      } else {
        for (const auto & x : node->dynamic_deps_all()) { stack.push({x, DFSVisit::FIRST}); }
      }
      break;
    }
    case DFSVisit::SECOND: {
      // second visit: add edges to children
      for (const auto & x : node->static_deps()) { agedge(g, nodes[node], nodes[x], sta_edge_name, 1); }
      if (ys.has_value()) {
        for (const auto & x : node->dynamic_deps(*ys)) { agedge(g, nodes[node], nodes[x], dyn_edge_name, 1); }
      } else {
        for (const auto & x : node->dynamic_deps_all()) { agedge(g, nodes[node], nodes[x], dyn_edge_name, 1); }
      }
      break;
    }
    case DFSVisit::THIRD: {
      break;
    }
    }
  }

  // set node attributes
  std::string empty_literal = "";

  std::string shape_literal   = "shape";
  std::string expr_node_shape = "box";
  std::string var_node_shape  = "triangle";

  std::string color_literal    = "color";
  std::string expr_node_color  = "blue";
  std::string var_node_color   = "red";
  std::string other_node_color = "black";

  for (const auto [ptr, node] : nodes) {
    auto * varptr = dynamic_cast<const VarBase *>(ptr);
    if (varptr != nullptr) {
      agsafeset(node, color_literal.data(), var_node_color.data(), empty_literal.data());
      agsafeset(nodes[ptr], shape_literal.data(), var_node_shape.data(), empty_literal.data());
    } else {
      agsafeset(node, color_literal.data(), other_node_color.data(), empty_literal.data());
    }
  }
  for (const auto * ptr : exprs) {
    agsafeset(nodes[ptr], color_literal.data(), expr_node_color.data(), empty_literal.data());
    agsafeset(nodes[ptr], shape_literal.data(), expr_node_shape.data(), empty_literal.data());
  }

  char * result;
  size_t len;
  FILE * file = open_memstream(&result, &len);
  agwrite(g, file);
  std::string ret(result, len);
  delete[] result;

  agclose(g);

  return ret;
}

}  // namespace smooth::calib
