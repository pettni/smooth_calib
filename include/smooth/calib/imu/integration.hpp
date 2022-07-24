// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <memory>

#include <smooth/galilei.hpp>

namespace smooth::calib {

// TODO Add QUEST orientation calculation using magnetometer + acceleration
//
//  Align [0, 0, 1]  with acc
//  Align [1, 0, 0]  with acc x (mag x acc)
//
// Same old orientation alignment algo.
//
// TODO Use quest + integration to integrate the IMU.
//
// Also need to propagate noise through that algo..
//
// That's pretty easy since it's the solution of a NLSQ
//
// \sum_i \| yi - R xi \|

/**
 * @brief Integrate IMU measurements to get sensor pose.
 *
 * The IMU state is (R_WB, v_W, p_W) where
 *  - R_WB is the rotation of the sensor
 *  - v_W is the sensor velocity in the world frame
 *  - p_W is the sensor position in the world frame
 * It is embedded into the Galileian group as
 * (R_WB, v_W, p_W) ~ Gal(R_WB, v_W, p_W, 0).
 *
 * A fourth order runge kutta scheme is used.
 *
 * @todo Add biases
 * @todo Add noise propagation and keep track integrand covariance
 */
class ImuIntegrator
{
public:
  using CovT = TangentMap<Galileid>;

  /**
   * @brief Integrator parameters.
   */
  struct Config
  {
    double g{9.82};         /// gravitational acceleration [m/s2]
    double orient_std{1.};  /// covariance for orientation update
    bool joseph{true};      /// use Joseph update
  };

  /**
   * @brief Constructor with default parameters.
   */
  ImuIntegrator();

  /**
   * @brief Constructor.
   *
   * @param config integrator parameters.
   */
  ImuIntegrator(const Config & config);

  /**
   * @brief Destructor.
   */
  ~ImuIntegrator();

  /**
   * @brief Reset the state of the integrator.
   *
   * @param imu integrator value
   * @param cov integrator covariance (must be positive definite)
   */
  void reset(const smooth::Galileid & imu, const CovT & cov = CovT::Identity());

  /**
   * @brief Access the state of the integrator.
   */
  const smooth::Galileid & state() const;

  /**
   * @brief Integrate one step.
   *
   * @param vel_rot_S rotational velocity in the sensor frame
   * @param acc_lin_S linear acceleration in the sensor frame
   * @param dt time step
   */
  void step(const Eigen::Vector3d & vel_rot_S, const Eigen::Vector3d & acc_lin_S, double dt);

  /**
   * @brief Fuse in orientation measurement based on acceleration and magnetometer.
   *
   * @param magfield_S magnetic field measurement in the sensor frame
   * @param acc_lin_S linear acceleration in the sensor frame
   */
  void orient(const Eigen::Vector3d & magfield_S, const Eigen::Vector3d & acc_lin_S);

private:
  Config m_config;

  struct Impl;
  std::unique_ptr<Impl> m_impl;
};

}  // namespace smooth::calib
