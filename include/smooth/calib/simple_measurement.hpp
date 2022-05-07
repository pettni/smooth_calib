#pragma once

#include <Eigen/Core>
#include <smooth/se3.hpp>

#include "residual.hpp"

namespace smooth::calib {

/**
 * @brief A Measurement is a function that models the sensor output.
 */
class SimpleResidual : public Residual
{
public:
  /**
   * @brief Data for evaluating SimpleResidual
   */
  struct EvalData
  {
    /// @brief Sensor kinematics.
    struct Kinematics
    {
      /// @brief Sensor pose in body frame.
      SE3d P_WS;
      /// @brief Sensor velocity.
      Tangent<SE3d> v_S;
      /// @brief Sensor acceleration.
      Tangent<SE3d> a_S;
    } kin;
    /// @brief Sensor intrinsics.
    Eigen::VectorXd intr;
    /// @brief Measurement variable.
    Eigen::VectorXd meas;
  };

  virtual ~SimpleResidual();

  /**
   * @brief Evaluate measurement function.
   *
   * @param data measurement function variables
   * @return residual vector of size n_y()
   */
  virtual Eigen::VectorXd h(const EvalData & data) const = 0;

  /**
   * @brief Derivative w.r.t. sensor pose.
   *
   * @param data movement of Sensor.
   *
   * @return matrix of size n_y x 6, or nullopt if h does not depend on velocity.
   */
  virtual std::optional<Eigen::MatrixXd> dh_dPS(const EvalData & data) const;

  /**
   * @brief Derivative w.r.t. sensor velocity.
   *
   * @param data movement of Sensor.
   *
   * @return matrix of size n_y x 6, or nullopt if h does not depend on velocity.
   */
  virtual std::optional<Eigen::MatrixXd> dh_dvS(const EvalData & data) const;

  /**
   * @brief Derivative w.r.t. sensor acceleration.
   *
   * @param data movement of Sensor.
   *
   * @return matrix of size n_y x 6, or nullopt if h does not depend on acceleration.
   */
  virtual std::optional<Eigen::MatrixXd> dh_daS(const EvalData & data) const;

  /**
   * @brief Derivative w.r.t. intrinsics.
   *
   * @param data movement of Sensor.
   *
   * @return matrix of size n_y x n_int, or nullopt if h does not depend on intrinsics.
   */
  virtual std::optional<Eigen::MatrixXd> dh_dintr(const EvalData & data) const;

  /**
   * @brief Derivative w.r.t. additional variables.
   *
   * @param vars movement of Sensor.
   *
   * @return matrix of size n_additional x n_int, or nullopt if h does not depend on intrinsics.
   */
  virtual std::optional<Eigen::MatrixXd> dh_dmeas(const EvalData & data) const;

protected:
  /**
   * @brief Constructor.
   *
   * @param n_meas Number of measurement variables.
   */
  SimpleResidual(int n_meas = 0);

private:
  /// @brief Number of extra variables.
  int m_n_meas;
  /// @brief prior of var_meas.
  Eigen::VectorXd var_meas_prior;
  /// @brief Standard deviation of var_meas.
  Eigen::VectorXd var_meas_std;
};

}  // namespace smooth::calib
