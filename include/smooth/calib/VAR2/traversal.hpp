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
 * @brief Recursively evaluate expressions.
 *
 * TODO: ys should contain variable values and get passed in.
 * TODO: also pass in optional DerivativeMap that is updated in place.
 *
 * TODO (efficiency): Remember visited nodes to prevent re-visits.
 */
ValueMap recursive_evaluate(const ExprBase * expr);

/**
 * @brief Recursively evaluate expressions.
 */
ValueMap recursive_evaluate(std::span<const ExprBase * const> exprs);

template<typename X>
X recursive_evaluate(std::shared_ptr<Expr<X>> expr);

template<typename X>
X recursive_evaluate(std::shared_ptr<const Expr<X>> expr);

}  // namespace smooth::calib

#include "detail/traverasal_impl.hpp"
