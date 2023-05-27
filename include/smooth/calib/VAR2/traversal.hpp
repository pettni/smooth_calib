// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include <set>

#include "expr.hpp"
#include "var.hpp"

namespace smooth::calib {

/**
 * @brief Extract all Variables in expression graph.
 */
std::set<const VarBase *> collect_variables(std::span<const ExprBase * const> exprs);

/**
 * @brief Extract all Variables in expression graph.
 */
std::set<const VarBase *> collect_variables(const ExprBase * expr);

/**
 * @brief Create initial ValueMap containing prior variable values,
 * and DerivativeMap containing identity matrices.
 */
std::pair<ValueMap, DerivativeMap> initialize_variables(std::set<const VarBase *> vars);

/**
 * @brief Recursively evaluate expressions.
 *
 * @note When calling this function ys and dys_das must be initialized with the values of all variables.
 *
 * @param[in, out] ys values of expressions
 * @param[in, out] dys_das derivatives of expressions w.r.t. variables at values
 * @param[in] exprs expressions to evaluate
 *
 * @todo: Remember visited nodes to prevent re-visits.
 */
void recursive_evaluate(ValueMap & ys, MaybeRef<DerivativeMap> dys_das, std::span<const ExprBase * const> exprs);

/**
 * @brief Recursively evaluate expressions.
 *
 * @note When calling this function ys and dys_das must be initialized with the values of all variables.
 *
 * @param[in, out] ys values
 * @param[in, out] dys_das derivatives of values w.r.t. atomics
 */
void recursive_evaluate(ValueMap & ys, MaybeRef<DerivativeMap> dys_das, const ExprBase * expr);

/**
 * @brief Evaluate typed expression.
 */
template<typename X>
X recursive_evaluate(ValueMap & ys, MaybeRef<DerivativeMap> dys_das, std::shared_ptr<Expr<X>> expr);

/**
 * @brief Evaluate typed expression.
 */
template<typename X>
X recursive_evaluate(ValueMap & ys, MaybeRef<DerivativeMap> dys_das, std::shared_ptr<const Expr<X>> expr);

}  // namespace smooth::calib

#include "detail/traversal_impl.hpp"
