// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include <set>

#include "expr.hpp"
#include "var.hpp"

namespace smooth::calib {

/**
 * @brief Collect all Variables in expression graph.
 */
std::set<const VarBase *> collect_variables(std::span<const ExprBase * const> exprs);

/**
 * @brief Collect all Variables in expression graph.
 */
std::set<const VarBase *> collect_variables(const ExprBase * expr);

/**
 * @brief Create initial ValueMap containing prior variable values,
 * and DerivativeMap containing identity matrices.
 */
std::pair<ValueMap, DerivativeMap> initialize_variables(std::set<const VarBase *> vars);

/**
 * @brief Recursively evaluate expressions for given variable values.
 *
 * @note When calling this function ys and dys_das must be initialized with the values of all variables.
 *
 * @note Values of all dependent expressions are re-computed from variable values.
 *
 * @param[in, out] ys values of expressions
 * @param[in, out] dys_das derivatives of expressions w.r.t. variables at values
 * @param[in] exprs expressions to evaluate
 *
 * @todo: Remember visited nodes to prevent re-visits.
 */
void recursive_evaluate(ValueMap & ys, MaybeRef<DerivativeMap> dys_das, std::span<const ExprBase * const> exprs);

/**
 * @brief Recursively evaluate expression for given variable values.
 *
 * @note When calling this function ys and dys_das must be initialized with the values of all variables.
 *
 * @note Values of all dependent expressions are re-computed from variable values.
 *
 * @param[in, out] ys values
 * @param[in, out] dys_das derivatives of values w.r.t. atomics
 */
void recursive_evaluate(ValueMap & ys, MaybeRef<DerivativeMap> dys_das, const ExprBase * expr);

/**
 * @brief Recursively evaluate expressions using prior variable values.
 *
 * @param exprs list of expressions to evaluate
 *
 * @return {ys, dys_das} values of all expressions in expression tree, and their derivatives w.r.t. variables.
 */
std::pair<ValueMap, DerivativeMap> recursive_evaluate(std::span<const ExprBase * const> exprs);

/**
 * @brief Recursively evaluate expressions using prior variable values.
 *
 * @param expr expression to evaluate
 *
 * @return {ys, dys_das} values of all expressions in expression tree, and their derivatives w.r.t. variables.
 */
std::pair<ValueMap, DerivativeMap> recursive_evaluate(const ExprBase * expr);

/**
 * @brief Evaluate typed expression.
 *
 * @param[in, out] ys values
 * @param[in, out] dys_das derivatives
 * @param[in] expr expression to evaluate
 *
 * @return expression value
 */
template<typename X>
X recursive_evaluate(ValueMap & ys, MaybeRef<DerivativeMap> dys_das, std::shared_ptr<const Expr<X>> expr);

/**
 * @brief Evaluate typed expression using variable priors.
 *
 * @param expr expression to evaluate
 *
 * @return {x, dx_das} expression value and derivatives of expression w.r.t. variables
 */
template<typename X>
std::pair<X, Der> recursive_evaluate(std::shared_ptr<const Expr<X>> expr);

/**
 * @brief Render expression graph in dot language.
 *
 * If 'ys' is provided, only active dynamic dependencies are drawn. If it is not provided, all dynamic dependencies are
 * drawn.
 *
 * @param ys expression values
 *
 * @return string containing the graph in dot format
 */
std::string render_graph(std::span<const ExprBase * const> exprs, MaybeRef<const ValueMap> ys = {});

}  // namespace smooth::calib

#include "detail/traversal_impl.hpp"
