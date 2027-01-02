// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include <memory>
#include <optional>

#include <ezconfig/factory.hpp>

#include "smooth/calib/algebra/exprs/expr_base.hpp"

namespace smooth::calib {

class TrajBase
{
public:
  struct FactoryArg
  {
    const std::unordered_map<std::string, std::shared_ptr<ExprBase>> & exprs;
    const std::unordered_map<std::string, std::shared_ptr<TrajBase>> & trajs;
  };

  using Factory = ezconfig::Factory<TrajBase, const YAML::Node &, const FactoryArg &>;
  static Factory & factory();

  virtual ~TrajBase();
  virtual Eigen::Index dof() const = 0;

  static std::shared_ptr<TrajBase> Create(const YAML::Node & yaml, const FactoryArg & args);

  /**
   * @brief Set name of trajectory.
   */
  void set_name(std::string_view name) const;

  /**
   * @brief Access name of trajectory.
   */
  std::string name() const;

protected:
  TrajBase();

private:
  mutable std::optional<std::string> m_name;
};

}  // namespace smooth::calib

/// @brief Macro to register a trajectory class with the global factory.
#define CALIB_TRAJ_REGISTER(tag, Derived, Config)                                      \
  [[maybe_unused]] static const bool EZCONFIG_JOIN(calib_registration_, __COUNTER__) = \
    (::smooth::calib::TrajBase::factory().add(                                         \
       tag,                                                                            \
       [](const YAML::Node & y, const ::smooth::calib::TrajBase::FactoryArg & args) {  \
         return std::make_unique<Derived>(y.as<Config>(), args);                       \
       }),                                                                             \
     true);
