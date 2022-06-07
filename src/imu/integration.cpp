// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/imu/integration.hpp"

#include <boost/numeric/odeint.hpp>
#include <smooth/compat/odeint.hpp>

namespace smooth::calib {

struct ImuIntegrator::Impl
{
  using state_t = smooth::Galileid;
  using deriv_t = smooth::Tangent<smooth::Galileid>;

  void operator()(const state_t & x, deriv_t & dx, double)
  {
    dx.segment<3>(0) = acc_lin - g * x.so3().inverse().matrix().col(2);  // dv
    dx.segment<3>(3) = x.so3().inverse() * x.r3_v();                     // dp
    dx(6)            = 0.;                                               // ds
    dx.segment<3>(7) = vel_rot;                                          // drot
  }

  double g;
  Eigen::Vector3d acc_lin;
  Eigen::Vector3d vel_rot;

  smooth::Galileid imu = smooth::Galileid::Identity();

  boost::numeric::odeint::
    runge_kutta4<state_t, double, deriv_t, double, boost::numeric::odeint::vector_space_algebra>
      stepper{};
};

ImuIntegrator::ImuIntegrator() : m_config(Config{}), m_impl(std::make_unique<Impl>()) {}

ImuIntegrator::ImuIntegrator(const Config & config)
    : m_config(config), m_impl(std::make_unique<Impl>())
{}

ImuIntegrator::~ImuIntegrator() = default;

/**
 * @brief Reset the state of the integrator.
 */
void ImuIntegrator::reset(const smooth::Galileid & imu)
{
  m_impl->imu = imu;
  m_impl->imu.r1_t().setZero();  // not part of IMU state
}

/**
 * @brief Access the state of the integrator.
 */
const smooth::Galileid & ImuIntegrator::state() const { return m_impl->imu; }

/**
 * @brief Integrate one step.
 *
 * @param[in, out] imu state
 * @param vel_rot_S rotational velocity in the sensor frame
 * @param acc_lin_S linear acceleration in the sensor frame
 * @param dt time step
 */
void ImuIntegrator::update(
  const Eigen::Vector3d & vel_rot_S, const Eigen::Vector3d & acc_lin_S, double dt)
{
  m_impl->g       = m_config.g;
  m_impl->vel_rot = vel_rot_S;
  m_impl->acc_lin = acc_lin_S;
  m_impl->stepper.do_step(*m_impl, m_impl->imu, 0., dt);
}

}  // namespace smooth::calib
