// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include <set>

#include "expr.hpp"
#include "var.hpp"

namespace smooth::calib {

/**
 * @brief Extract all Variables in expression graph.
 */
std::set<const VarBase *> collect_variables(const ExprBase * expr);

/**
 * @brief Extract all Variables in expression graph.
 */
std::set<const VarBase *> collect_variables(std::span<const ExprBase * const> exprs);

/**
 * @brief Create initial ValueMap containing prior variable values,
 * and DerivativeMap containing identity matrices.
 */
std::pair<ValueMap, DerivativeMap> initialize_variables(std::set<const VarBase *> vars);

/**
 * @brief Recursively evaluate expressions.
 *
 * @param[in, out] ys values
 * @param[in, out] dys_das derivatives of values w.r.t. atomics
 *
 * TODO (efficiency): Remember visited nodes to prevent re-visits.
 */
void recursive_evaluate(ValueMap & ys, MaybeRef<DerivativeMap> dys_das, const ExprBase * expr);

/**
 * @brief Recursively evaluate expressions.
 *
 * @param[in, out] ys values
 */
void recursive_evaluate(ValueMap & ys, MaybeRef<DerivativeMap> dys_das, std::span<const ExprBase * const> exprs);

template<typename X>
X recursive_evaluate(ValueMap & ys, MaybeRef<DerivativeMap> dys_das, std::shared_ptr<Expr<X>> expr);

template<typename X>
X recursive_evaluate(ValueMap & ys, MaybeRef<DerivativeMap> dys_das, std::shared_ptr<const Expr<X>> expr);

}  // namespace smooth::calib

#include "detail/traversal_impl.hpp"
