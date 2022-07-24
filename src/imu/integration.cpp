// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/imu/integration.hpp"

#include <boost/numeric/odeint.hpp>
#include <smooth/compat/odeint.hpp>

#include "smooth/calib/math.hpp"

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

  // TODO need derivative of it

  double g;
  Eigen::Vector3d acc_lin;
  Eigen::Vector3d vel_rot;

  smooth::Galileid imu = smooth::Galileid::Identity();
  CovT cov             = CovT::Identity();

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
void ImuIntegrator::reset(const smooth::Galileid & imu, const CovT & cov)
{
  m_impl->imu = imu;
  m_impl->imu.r1_t().setZero();  // not part of IMU state

  m_impl->cov = cov;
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
void ImuIntegrator::step(
  const Eigen::Vector3d & vel_rot_S, const Eigen::Vector3d & acc_lin_S, double dt)
{
  m_impl->g       = m_config.g;
  m_impl->vel_rot = vel_rot_S;
  m_impl->acc_lin = acc_lin_S;
  m_impl->stepper.do_step(*m_impl, m_impl->imu, 0., dt);

  // TODO: step covariance (need derivative of RHS wrt x...)
}

void ImuIntegrator::orient(const Eigen::Vector3d & magfield_S, const Eigen::Vector3d & acc_lin_S)
{
  using Vec3 = Eigen::Vector3d;

  // figure out orientation
  const Vec3 up    = acc_lin_S.normalized();
  const Vec3 north = up.cross(magfield_S.cross(up)).normalized();

  // alignment pairs:
  // north with    [1 0 0]
  // up with       [0 0 1]
  std::vector<Vec3> pts_B{north, up};
  std::vector<Vec3> pts_W{Vec3{1., 0., 0.}, Vec3{0., 0., 1.}};

  const auto rot_WB = rotation_align_points(pts_B, pts_W);
  smooth::SO3d R_WB{Eigen::Quaterniond{rot_WB}};

  // measurement covariance
  Eigen::Matrix3d R = m_config.orient_std * Eigen::Matrix3d::Identity();

  // measurement function is h(x) = R
  // it's derivative is [0 0 0 I]
  Eigen::Matrix<double, 3, 10> H;
  H.leftCols(7).setZero();
  H.rightCols(3).setIdentity();

  // S = H P H' + R                                                (1)
  const Eigen::Matrix3d S = H * m_impl->cov * H.transpose() + R;

  // solve for Kalman gain: K S = P H'  <=>  S K' = H P            (2)
  const Eigen::Matrix<double, 10, 3> K =
    S.template selfadjointView<Eigen::Upper>().ldlt().solve(H * m_impl->cov).transpose();

  // update estimate and covariance
  m_impl->imu += K * (R_WB - m_impl->imu.so3());
  const CovT A = CovT::Identity() - K * H;
  if (m_config.joseph) {
    m_impl->cov = A * m_impl->cov * A.transpose() + K * R * K.transpose();
  } else {
    m_impl->cov.applyOnTheLeft(A);
  }

  // Proof that updates are mathematically equivalent:
  // from (1) + (2): K S = P H'  =>  K S K' = P H' K'  =>  K (H P H' + R) K' = P H' K'
  // Therefore,
  // A P A' + K R K' = (I - KH) P (I - H' K') + K R K'
  // = P - K H P - P H' K' + K H P H' K' + K R K' = (I - K H) P = A P
}

}  // namespace smooth::calib
