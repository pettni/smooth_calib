// Copyright (C) 2022 Petter Nilsson. MIT License.

// clang-format off
#include <smooth/compat/autodiff.hpp>
// clang-format on

#include "smooth/calib/imu/integration.hpp"

#include <boost/numeric/odeint.hpp>
#include <smooth/compat/odeint.hpp>
#include <smooth/diff.hpp>

#include "smooth/calib/math.hpp"

using namespace boost::numeric::odeint;

namespace smooth::calib {

template<typename T>
using Vec3 = Eigen::Vector3<T>;
template<typename T>
using X = smooth::Galilei<T>;
template<typename T>
using TX = smooth::Tangent<smooth::Galilei<T>>;

using Vec3d = Vec3<double>;
using Xd    = X<double>;
using TXd   = TX<double>;

// IMU dynamics on Galilei group: d x = imu_f(x, vel_rot, acc_lin, g)
inline const auto imu_f =
  []<typename T>(const X<T> & x, const Vec3<T> & vel_rot, const Vec3<T> & acc_lin, T g) -> TX<T> {
  TX<T> ret;
  ret.template segment<3>(0) = acc_lin - g * x.so3().inverse().matrix().col(2);  // dv
  ret.template segment<3>(3) = x.so3().inverse() * x.r3_v();                     // dp
  ret(6)                     = 0.;                                               // ds
  ret.template segment<3>(7) = vel_rot;                                          // drot
  return ret;
};

struct ImuIntegrator::Impl
{
  Xd imu   = Xd::Identity();
  CovT cov = CovT::Identity();

  runge_kutta4<Xd, double, TXd, double, vector_space_algebra> stepper_x{};
  runge_kutta4<CovT, double, CovT, double, vector_space_algebra> stepper_cov{};
};

ImuIntegrator::ImuIntegrator() : m_config(Config{}), m_impl(std::make_unique<Impl>()) {}

ImuIntegrator::ImuIntegrator(const Config & config)
    : m_config(config), m_impl(std::make_unique<Impl>())
{}

ImuIntegrator::~ImuIntegrator() = default;

void ImuIntegrator::reset(const smooth::Galileid & imu, const CovT & cov)
{
  m_impl->imu = imu;
  m_impl->imu.r1_t().setZero();  // not part of IMU state

  m_impl->cov = cov;
}

const smooth::Galileid & ImuIntegrator::state() const { return m_impl->imu; }

void ImuIntegrator::step(
  const Eigen::Vector3d & vel_rot_S, const Eigen::Vector3d & acc_lin_S, double dt)
{
  const auto cov_ode = [&](const CovT & cov, CovT & dcov, double) {
    const auto [fval, df_dg] = diff::dr<1, diff::Type::Autodiff>(
      imu_f, wrt(m_impl->imu, vel_rot_S, acc_lin_S, m_config.g), std::index_sequence<0>{});
    const CovT A = -ad<Xd>(fval) + df_dg;
    dcov         = (A * cov + cov * A.transpose()).template selfadjointView<Eigen::Upper>();
    dcov.diagonal().head(3).array() += m_config.acc_lin_cov;
    dcov.diagonal().tail(3).array() += m_config.vel_rot_cov;
  };
  m_impl->stepper_cov.do_step(cov_ode, m_impl->cov, 0., dt);

  const auto state_ode = [&](const Xd & g, TXd & dg, double) {
    dg = imu_f(g, vel_rot_S, acc_lin_S, m_config.g);
  };
  m_impl->stepper_x.do_step(state_ode, m_impl->imu, 0., dt);
}

void ImuIntegrator::orient(const Eigen::Vector3d & magfield_S, const Eigen::Vector3d & acc_lin_S)
{
  using Vec3 = Eigen::Vector3d;

  // figure out orientation
  const Vec3 up    = acc_lin_S.normalized();
  const Vec3 north = up.cross(magfield_S.cross(up)).normalized();

  // alignment pairs:
  // north with    [0 1 0]
  // up with       [0 0 1]
  Eigen::Matrix<double, 3, 2> pts_B, pts_W;
  pts_B.col(0) << north;
  pts_B.col(1) << up;
  pts_W.col(0) << 0., 1., 0.;
  pts_W.col(1) << 0., 0., 1.;

  const auto rot_WB = rotation_align_points(pts_B.colwise(), pts_W.colwise());
  smooth::SO3d z{Eigen::Quaterniond{rot_WB}};

  // measurement covariance
  Eigen::Matrix3d R = m_config.orient_cov * Eigen::Matrix3d::Identity();

  // measurement function is h(x) = R, its derivative is [0 0 0 I]
  Eigen::Matrix<double, 3, 10> H = Eigen::Matrix<double, 3, 10>::Zero();
  H.rightCols(3).setIdentity();

  // S = H P H' + R                                                (1)
  const Eigen::Matrix3d S = H * m_impl->cov * H.transpose() + R;

  // solve for Kalman gain: K S = P H'  <=>  K = (Sinv * H P)'     (2)
  const Eigen::Matrix<double, 10, 3> K =
    S.template selfadjointView<Eigen::Upper>().ldlt().solve(H * m_impl->cov).transpose();

  // update estimate and covariance
  m_impl->imu += K * (z - m_impl->imu.so3());
  const CovT A = CovT::Identity() - K * H;
  if (m_config.use_joseph) {
    m_impl->cov = A * m_impl->cov * A.transpose();
    m_impl->cov.noalias() += K * R * K.transpose();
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
