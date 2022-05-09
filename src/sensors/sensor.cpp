// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/sensors/sensor.hpp"

namespace smooth::calib {

Sensor::Sensor(std::string name, int n_intr)
    : m_name(std::move(name)), m_t_BS(std::make_shared<Var<double>>(0., VecXd::Ones(1))),
      m_P_BS(std::make_shared<Var<SE3d>>(SE3d::Identity(), VecXd::Ones(6))),
      m_intr(std::make_shared<Var<VecXd>>(VecXd::Zero(n_intr), VecXd::Ones(n_intr)))
{}

Sensor::~Sensor() = default;

const std::string & Sensor::name() const { return m_name; }

const Var<double> & Sensor::t_BS() const { return *m_t_BS; }
const Var<SE3d> & Sensor::P_BS() const { return *m_P_BS; }
const Var<VecXd> & Sensor::intr() const { return *m_intr; }

std::shared_ptr<Var<double>> & Sensor::t_BS() { return m_t_BS; }
std::shared_ptr<Var<SE3d>> & Sensor::P_BS() { return m_P_BS; }
std::shared_ptr<Var<VecXd>> & Sensor::intr() { return m_intr; }

}  // namespace smooth::calib
