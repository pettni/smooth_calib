// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "residual.hpp"
#include "smooth/calib/sensors/dynamics.hpp"

namespace smooth::calib {

/**
 * @brief Acceleration "measurement" from a dynamics "sensor".
 *
 * The "measurement" function is:
 *
 *   h(x, v, a, intr) = a - f(t, x, v, intr)
 *
 * The "measured" value is set to zero, so that the residual is the same:
 *
 *   r(x, v, a, intr) = h(x, v, a, intr).
 */
class DynamicsResidual : public Residual
{
public:
  /**
   * @brief Constructor.
   *
   * @param sensor Dynamics model.
   * @param t time of evaluation.
   * @param sqrt_inf square root information of measurement.
   */
  DynamicsResidual(
    const std::shared_ptr<const Dynamics> & sensor, double t_S, const Mat6d & sqrt_inf = Mat6d::Identity());

  // Overrides
  Eigen::Index dof() const override;

protected:
  void eval_impl(Eigen::VectorXd & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das)
    const override;

private:
  /// @brief Mesaurement time
  double m_t_S{};
  /// @brief Mesaurement value
  Eigen::Vector3d m_y{};
  /// @brief Measurement square root information.
  Mat6d m_sqrt_inf{Mat6d::Identity()};
  /// @brief Sensor kinematics in body frame.
  std::shared_ptr<const Expr<SE3d>> m_P_WS;
  std::shared_ptr<const Expr<Tangent<SE3d>>> m_v_S, m_a_S;
  /// @brief Sensor
  std::shared_ptr<const Dynamics> m_sensor;
};

}  // namespace smooth::calib
