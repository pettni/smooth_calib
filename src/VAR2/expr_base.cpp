// Copyright (C) 2023 Petter Nilsson. MIT License.

#include "smooth/calib/VAR2/expr_base.hpp"

#include <ranges>

#include <fmt/format.h>

namespace smooth::calib {

ExprBase::ExprBase() = default;

ExprBase::~ExprBase() = default;

ExprType ExprBase::type() const
{
  constexpr auto pred    = [](const auto * ptr) { return ptr->type() == ExprType::FIXED; };
  bool all_static_fixed  = std::ranges::all_of(static_deps(), pred);
  bool all_dynamic_fixed = std::ranges::all_of(dynamic_deps_all(), pred);
  return (all_static_fixed && all_dynamic_fixed) ? ExprType::FIXED : ExprType::DERIVED;
}

std::span<const ExprBase * const> ExprBase::static_deps() const { return m_static_deps; }

std::span<const ExprBase * const> ExprBase::dynamic_deps(const ValueMap &) const { return {}; }

std::span<const ExprBase * const> ExprBase::dynamic_deps_all() const { return {}; }

void ExprBase::set_name(std::string_view name) const { m_name = name; }

std::string ExprBase::name() const
{
  if (m_name.has_value()) {
    return *m_name;
  } else {
    return std::to_string(reinterpret_cast<uintptr_t>(this));
  }
}

/**
 * @brief Register static dependency.
 */
void ExprBase::register_static_dep(const ExprBase * ptr) { m_static_deps.push_back(ptr); }
void ExprBase::register_static_dep(const std::shared_ptr<const ExprBase> & ptr) { m_static_deps.push_back(ptr.get()); }

}  // namespace smooth::calib
