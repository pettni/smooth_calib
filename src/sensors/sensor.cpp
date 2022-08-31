// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/sensors/sensor.hpp"

#include <fmt/format.h>
#include <fmt/ostream.h>

namespace smooth::calib {

Sensor::Sensor(std::string name, int n_intr)
    : m_name(std::move(name)), m_t_BS(Var<double>::Create(0., VecXd::Ones(1))),
      m_P_BS(Var<SE3d>::Create(SE3d::Identity(), VecXd::Ones(6))),
      m_intr(Var<VecXd>::Create(VecXd::Zero(n_intr), VecXd::Ones(n_intr)))
{
  fmt::print("CONSTRUCTED VARIABLE {}\n", m_name);
  fmt::print(" t_BS: {} \n", reinterpret_cast<void *>(m_t_BS.get()));
  fmt::print(" P_BS: {} \n", reinterpret_cast<void *>(m_P_BS.get()));
  fmt::print(" intr: {} \n", reinterpret_cast<void *>(m_intr.get()));
}

Sensor::~Sensor() = default;

const std::string & Sensor::name() const { return m_name; }

const std::shared_ptr<Var<double>> & Sensor::t_BS() const { return m_t_BS; }
const std::shared_ptr<Var<SE3d>> & Sensor::P_BS() const { return m_P_BS; }
const std::shared_ptr<Var<VecXd>> & Sensor::intr() const { return m_intr; }

void Sensor::set_t_BS(std::shared_ptr<Var<double>> var) { m_t_BS = std::move(var); }
void Sensor::set_P_BS(std::shared_ptr<Var<SE3d>> var) { m_P_BS = std::move(var); }
void Sensor::set_intr(std::shared_ptr<Var<VecXd>> var) { m_intr = std::move(var); }

std::string Sensor::description() const
{
  std::stringstream ss;
  ss << fmt::format("{}:\n", m_name);
  ss << fmt::format("  P_BS [{}]:\n", reinterpret_cast<void *>(m_P_BS.get()));
  ss << fmt::format("    prior: {}\n", std::get<SE3d>(m_P_BS->prior_val_variant()).coeffs().transpose());
  ss << fmt::format("    stdev: {}\n", m_P_BS->prior_std().transpose());
  ss << fmt::format("  t_BS [{}]:\n", reinterpret_cast<void *>(m_t_BS.get()));
  ss << fmt::format("    prior: {}\n", std::get<double>(m_t_BS->prior_val_variant()));
  ss << fmt::format("    stdev: {}\n", m_t_BS->prior_std());
  ss << fmt::format("  intr [{}]:\n", reinterpret_cast<void *>(m_intr.get()));
  ss << fmt::format("    prior: {}\n", std::get<VecXd>(m_intr->prior_val_variant()).transpose());
  ss << fmt::format("    stdev: {}\n", m_intr->prior_std().transpose());
  return ss.str();
}

}  // namespace smooth::calib
