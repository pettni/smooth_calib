// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <memory>

#include "../variables/kinematic/kinematic_var.hpp"
#include "residual.hpp"

namespace smooth::calib {

/**
 * @brief A residual is a function
 *  h : X \times SE3d \times R6 \times R6 -> R^{n_y},
 *
 *  h({x_i}, P_WB(t), v_B(t), a_B(t))
 *
 * where
 *  - X is a set optimization variables.
 *  - P_WB(t) is the robot pose
 *  - v_B(t) is the robot velocity
 *  - a_B(t) is the robot acceleration
 */
class KinematicResidual : public Residual
{
public:
  /**
   * @brief Create KinematicResidual without a trajectory.
   */
  KinematicResidual();

  /**
   * @brief Create KinematicResidual and new trajectory.
   */
  KinematicResidual(double t0, double t1, double dt);

  /**
   * @brief Create KinematicResidual with existing trajectory..
   */
  KinematicResidual(std::shared_ptr<KinematicVar<SE3d>> trajectory);

  /**
   * @brief Smallest and largest time that Residual uses kinematics information.
   */
  virtual std::pair<double, double> t_lim() const = 0;

  /**
   * @brief Access trajectory.
   */
  std::shared_ptr<KinematicVar<SE3d>> trajectory() const;

  /**
   * @brief Set trajectory.
   */
  void set_trajectory(std::shared_ptr<KinematicVar<SE3d>>);

  /**
   * @brief Report all non-kinematidcs variables that are required to calculate Residual.
   */
  virtual std::vector<const VarBase *> variables_nonkinematic() const = 0;

  std::vector<const VarBase *> variables() const override;

protected:
  std::shared_ptr<KinematicVar<SE3d>> m_trajectory{};
};

}  // namespace smooth::calib
