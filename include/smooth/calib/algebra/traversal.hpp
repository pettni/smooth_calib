// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include <set>

#include "exprs/expr.hpp"
#include "exprs/var_base.hpp"

namespace smooth::calib {

/**
 * @brief Collect all Variables in expression graph.
 */
std::set<const VarBase *> collect_variables(std::span<const ExprBase * const> exprs);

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
 * @brief Evaluate expression.
 *
 * If variable values are not given the prior variable values are used.
 *
 * @param expr expression to evaluate
 * @param ys variable values
 *
 * @return expression value
 */
AnyManifold evaluate(const ExprBase & expr, MaybeRef<ValueMap> ys = std::nullopt);

/**
 * @brief Evaluate expression (typed).
 */
template<typename X>
X evaluate(const Expr<X> & expr, MaybeRef<ValueMap> ys = std::nullopt);

/**
 * @brief Evaluate expression and derivatives.
 *
 * If variable values are not given the prior variable values are used.
 *
 * @param expr expression to evaluate
 * @param ys variable values
 *
 * @return {x, dx_das} expression value and derivatives of expression w.r.t. variables
 */
std::pair<AnyManifold, Der> evaluate_der(const ExprBase & expr, MaybeRef<ValueMap> ys = std::nullopt);

/**
 * @brief Evaluate expression and its derivatives (types).
 */
template<typename X>
std::pair<X, Der> evaluate_der(const Expr<X> & expr, MaybeRef<ValueMap> ys = std::nullopt);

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

#include "traversal_impl.hpp"
