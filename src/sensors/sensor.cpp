// Copyright (C) 2023 Petter Nilsson. MIT License.

#include "smooth/calib/sensors/sensor.hpp"

#include <boost/hana/adapt_struct.hpp>
#include <ezconfig/yaml.hpp>
#include <ezconfig/yaml_types/hana.hpp>
#include <ezconfig/yaml_types/stl.hpp>
#include <fmt/format.h>
#include <fmt/ostream.h>

#include "smooth/calib/algebra/trajs/constant_impl.hpp"
#include "smooth/calib/algebra/trajs/product_impl.hpp"

namespace smooth::calib {

Sensor::Sensor() = default;

Sensor::Sensor(std::string name, std::shared_ptr<Traj<double>> t_WS, std::shared_ptr<Traj<SE3d>> P_WS)
    : name_(std::move(name)), t_WS_(std::move(t_WS)), P_WS_(std::move(P_WS))
{}

Sensor::Sensor(const Config & config, const FactoryArg & args) : name_(config.name)
{
  if (!config.t_WS.has_value()) {
    t_WS_ = ConstantTraj<double>::CreateFromVal(0.);
  } else {
    if (!args.trajs.contains(*config.t_WS)) {
      throw std::runtime_error(
        fmt::format("Sensor '{}': t_WS trajectory '{}' not found in 'trajs'", name_, *config.t_WS));
    }
    t_WS_ = std::dynamic_pointer_cast<Traj<double>>(args.trajs.at(*config.t_WS));
  }
  if (!args.trajs.contains(config.P_WS)) {
    throw std::runtime_error(fmt::format("Sensor '{}': P_WS trajectory '{}' not found in 'trajs'", name_, config.P_WS));
  }
  P_WS_ = std::dynamic_pointer_cast<Traj<SE3d>>(args.trajs.at(config.P_WS));
  if (t_WS_ == nullptr || P_WS_ == nullptr) {
    throw std::runtime_error(fmt::format("Sensor '{}': could not create t_WS and/or P_WS", name_));
  }
}

Sensor::~Sensor() = default;

std::shared_ptr<Sensor> Sensor::Create(const YAML::Node & yaml, const FactoryArg & args)
{
  return EZ_FACTORY_INSTANCE(Sensor, const YAML::Node &, const FactoryArg &).create(yaml.Tag(), yaml, args);
}

std::string Sensor::description() const
{
  std::stringstream ss;
  ss << fmt::format("{}:\n", name_);
  ss << fmt::format("  P_BS [{}]:\n", reinterpret_cast<void *>(P_WS_.get()));
  ss << fmt::format("  t_BS [{}]:\n", reinterpret_cast<void *>(t_WS_.get()));
  return ss.str();
}

std::shared_ptr<const Expr<double>> Sensor::t_W(double t_S) const
{
  // TODO: create product expression so we don't have to go via traj
  auto t_S_traj = ConstantTraj<double>::CreateFromVal(t_S);
  auto t_W_traj = ProductTraj<double>::Create(t_WS_, t_S_traj);  // addition
  return t_W_traj->x_const(t_S);
}

std::shared_ptr<const Expr<SE3d>> Sensor::P_WS(double t_S) const { return P_WS_->x(t_W(t_S)); }

std::shared_ptr<const Expr<Vec6d>> Sensor::v_S(double t_S) const { return P_WS_->v(t_W(t_S)); }

std::shared_ptr<const Expr<Vec6d>> Sensor::a_S(double t_S) const { return P_WS_->a(t_W(t_S)); }

}  // namespace smooth::calib

/// @brief Instantiate Sensor::Config yaml conversion
template struct YAML::convert<std::optional<std::string>>;
template struct YAML::convert<smooth::calib::Sensor::Config>;

/// @brief Define sensor global factory instance
EZ_FACTORY_DEFINE(smooth::calib::Sensor, const YAML::Node &, const smooth::calib::Sensor::FactoryArg &);
