#include "smooth/calib/sensor.hpp"

namespace smooth::calib {

Sensor::Sensor(std::string name, int n_intr)
    : m_name(std::move(name)), m_t_BS(0., VecX::Ones(1)), m_P_BS(SE3d::Identity(), VecX::Ones(6)),
      m_intr(VecX::Zero(n_intr), VecX::Ones(n_intr))
{}

Sensor::~Sensor() = default;

const std::string & Sensor::name() const { return m_name; }

const Var<double> & Sensor::t_BS() const { return m_t_BS; }
const Var<SE3d> & Sensor::P_BS() const { return m_P_BS; }
const Var<VecX> & Sensor::intr() const { return m_intr; }

Var<double> & Sensor::t_BS() { return m_t_BS; }
Var<SE3d> & Sensor::P_BS() { return m_P_BS; }
Var<VecX> & Sensor::intr() { return m_intr; }

}  // namespace smooth::calib
