// Copyright (C) 2023 Petter Nilsson. MIT License.

#include "smooth/calib/algebra/trajs/traj_base.hpp"

#include <yaml-cpp/yaml.h>

namespace smooth::calib {

TrajBase::TrajBase() = default;

TrajBase::~TrajBase() = default;

std::shared_ptr<TrajBase> TrajBase::Create(const YAML::Node & yaml, const FactoryArg & args)
{
  return EZ_FACTORY_INSTANCE(smooth::calib::TrajBase, const YAML::Node &, const smooth::calib::TrajBase::FactoryArg &)
    .create(yaml.Tag(), yaml, args);
}

void TrajBase::set_name(std::string_view name) const { m_name = name; }

std::string TrajBase::name() const { return m_name.value_or(std::to_string(reinterpret_cast<uintptr_t>(this))); }

}  // namespace smooth::calib

EZ_FACTORY_DEFINE(smooth::calib::TrajBase, const YAML::Node &, const smooth::calib::TrajBase::FactoryArg &);
