// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <optional>
#include <random>

#include "../../sensors/sensor.hpp"
#include "../kinematic_residual.hpp"

namespace smooth::calib {

/**
 * @brief A Measurement is a function that models output of a sensor from kinematics information.
 *
 * The measurement function is on the form
 *
 *  h(x, v, a, intr, extra) -> R^{n_y}
 *
 * with arguments being sensor kinematics (x, v, a), intrinsic sensor paramters \p
 * intr, and a potential extra variable \p extra.
 *
 * A measurement implements a residual
 *
 *  r(x, v, a, intr, extra) = h(x, v, a, intr, extra) - y,
 *
 * where y is the measured sensor output.
 */
class Measurement : public KinematicResidual
{
public:
  struct Config : public Residual::Config
  {
    /// @brief Name of dataset
    std::string dataset{};
    /// @brief Name of sensor
    std::string sensor{};
  };

  /**
   * @brief Data for evaluating measurement functions.
   */
  struct EvalData
  {
    /// @brief Sensor kinematics.
    struct Kinematics
    {
      /// @brief Time of measurement on sensor clock.
      double t_S;
      /// @brief Sensor pose in body frame.
      SE3d P_WS;
      /// @brief Sensor body velocity.
      Tangent<SE3d> v_S;
      /// @brief Sensor body acceleration.
      Tangent<SE3d> a_S;
    } kin;
    /// @brief Sensor intrinsics.
    VecXd intr;
    /// @brief Extra variable.
    VecXd extra;
  };

  virtual ~Measurement();

  //!@{
  //! Overrides
  Eigen::Index n_y() const override;
  std::pair<double, double> t_lim() const override;
  std::vector<const VarBase *> variables_nonkinematic() const override;
  VecXd operator()(const VariableManager & vm) const override;
  std::vector<JacobianBlock> Jblocks(const VariableManager & vm) const override;
  //!@}

  //!@{
  //! Accessors
  std::shared_ptr<const Sensor> sensor() const { return m_sensor; }
  std::shared_ptr<const Var<VecXd>> extravar() const { return m_extravar; }
  const VecXd & y() const { return m_y; }
  const MatXd & sqrt_inf() const { return m_sqrt_inf; }
  //!@}

  /**
   * @brief Evaluate measurement function.
   *
   * @param data measurement function variables
   * @return residual vector of size n_y()
   */
  virtual VecXd h(const EvalData & data) const = 0;

  /**
   * @brief Derivative w.r.t. sensor pose.
   *
   * @param data sensor data.
   *
   * @return matrix of size n_y x 6, or nullopt if h does not depend on velocity.
   */
  virtual std::optional<Eigen::MatrixXd> dh_dPS(const EvalData & data) const;

  /**
   * @brief Derivative w.r.t. sensor velocity.
   *
   * @param data sensor data.
   *
   * @return matrix of size n_y x 6, or nullopt if h does not depend on velocity.
   */
  virtual std::optional<Eigen::MatrixXd> dh_dvS(const EvalData & data) const;

  /**
   * @brief Derivative w.r.t. sensor acceleration.
   *
   * @param data sensor data.
   *
   * @return matrix of size n_y x 6, or nullopt if h does not depend on acceleration.
   */
  virtual std::optional<Eigen::MatrixXd> dh_daS(const EvalData & data) const;

  /**
   * @brief Derivative w.r.t. intrinsics.
   *
   * @param data sensor data.
   *
   * @return matrix of size n_y x n_int, or nullopt if h does not depend on intrinsics.
   */
  virtual std::optional<Eigen::MatrixXd> dh_dintr(const EvalData & data) const;

  /**
   * @brief Derivative w.r.t. additional variables.
   *
   * @param data sensor data.
   *
   * @return matrix of size n_additional x n_int, or nullopt if h does not depend on intrinsics.
   */
  virtual std::optional<Eigen::MatrixXd> dh_dextra(const EvalData & data) const;

  /**
   * @brief Update measurement with a randomized result from the internal measurement model
   *
   * @param kin kinematics information.
   * @param std standard deviation to use in sampling.
   * @param rng random number generator.
   * @param std_store standard deviation to store in measurement.
   *
   * @note Uses the prior values for sensor and extra variables.
   *
   * @note For testing purposes.
   */
  void sample_inplace(
    const EvalData::Kinematics & kin, const VecXd & std, std::default_random_engine & eng, const VecXd & std_store);

  /**
   * @brief As above, but store sampling standard deviation.
   */
  void sample_inplace(const EvalData::Kinematics & kin, const VecXd & std, std::default_random_engine & eng);

protected:
  /**
   * @brief Constructor.
   */
  Measurement(
    std::shared_ptr<const Sensor> sensor,
    double t_S,
    const VecXd & y,
    const MatXd & sqrt_inf,
    std::shared_ptr<const Var<VecXd>> extravar = nullptr);

private:
  /// @brief Sensor that performed measurement.
  std::shared_ptr<const Sensor> m_sensor;
  /// @brief Measurement time (sensor time).
  double m_t_S;
  /// @brief Measurement result.
  VecXd m_y;
  /// @brief Measurement square root information.
  MatXd m_sqrt_inf;
  /// @brief Extra variable
  std::shared_ptr<const Var<VecXd>> m_extravar;
};

}  // namespace smooth::calib
