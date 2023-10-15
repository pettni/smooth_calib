// Copyright (C) 2023 Petter Nilsson. MIT License.

#include "smooth/calib/algebra/exprs/expr_base.hpp"

#include <ranges>

#include <ezconfig/yaml.hpp>
#include <fmt/format.h>

namespace smooth::calib {

ExprBase::ExprBase() = default;

ExprBase::~ExprBase() = default;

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

EZ_YAML_DEFINE(smooth::calib::ExprBase);
