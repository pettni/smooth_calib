// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/sensors/sensor.hpp"

namespace smooth::calib {

Sensor::Sensor(std::string name, int n_intr)
    : m_name(std::move(name)), m_t_BS(Var<double>::Create(0., VecXd::Ones(1))),
      m_P_BS(Var<SE3d>::Create(SE3d::Identity(), VecXd::Ones(6))),
      m_intr(Var<VecXd>::Create(VecXd::Zero(n_intr), VecXd::Ones(n_intr)))
{}

Sensor::~Sensor() = default;

const std::string & Sensor::name() const { return m_name; }

const std::shared_ptr<Var<double>> & Sensor::t_BS() const { return m_t_BS; }
const std::shared_ptr<Var<SE3d>> & Sensor::P_BS() const { return m_P_BS; }
const std::shared_ptr<Var<VecXd>> & Sensor::intr() const { return m_intr; }

void Sensor::set_t_BS(std::shared_ptr<Var<double>> var) { m_t_BS = std::move(var); }
void Sensor::set_P_BS(std::shared_ptr<Var<SE3d>> var) { m_P_BS = std::move(var); }
void Sensor::set_intr(std::shared_ptr<Var<VecXd>> var) { m_intr = std::move(var); }

}  // namespace smooth::calib
