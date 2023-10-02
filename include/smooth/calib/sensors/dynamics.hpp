// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "sensor.hpp"
#include "smooth/calib/algebra/exprs/var.hpp"

namespace smooth::calib {

/**
 * @brief Model of robot dynamics.
 */
class Dynamics : public Sensor
{
public:
  /**
   * @brief Dynamical model.
   *
   * The model is on the form
   * \f[
   * \begin{aligned}
   *   \mathrm{d}^r x_t &= v, \\
   *   \frac{\mathrm{d}}{\mathrm{d}t} v &= f(t, x, v; \phi),
   * \end{aligned}
   * \f]
   * for \f$ f : (R, SE(3), R^6, R^n) \rightarrow R^6 \f$
   *
   * @param t time instant.
   * @param x pose in world.
   * @param v body velocity.
   * @param phi dynamical model parameters.
   *
   * @return body acceleration.
   */
  virtual Vec6d f(double t, const SE3d & x, const Vec6d & v, const VecXd & phi) const = 0;

  /// @brief (Right) derivative of f w.r.t. x
  virtual Mat6d df_dx(double t, const SE3d & x, const Vec6d & v, const VecXd & phi) const = 0;

  /// @brief Derivative of f w.r.t. v
  virtual Mat6d df_dv(double t, const SE3d & x, const Vec6d & v, const VecXd & phi) const = 0;

  /// @brief Derivative of f w.r.t. phi
  virtual Mat6xd df_dphi(double t, const SE3d & x, const Vec6d & v, const VecXd & phi) const = 0;

protected:
  /**
   * @brief Constructor.
   *
   * Optimization of t_BS is deactivated by setting its standard deviation to zero in the
   * constructor.
   */
  Dynamics(std::string name, int n_phi);

public:
  std::shared_ptr<Var<VecXd>> phi_;
};

}  // namespace smooth::calib
