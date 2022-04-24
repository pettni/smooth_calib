#ifndef SMOOTH__CALIB__SAMPLE_HPP_
#define SMOOTH__CALIB__SAMPLE_HPP_

#include <memory>

#include "sensor.hpp"

namespace smooth::calib {

struct Movement
{
  SE3d pose;
  Tangent<SE3d> vel;
  Tangent<SE3d> acc;
};

struct SampleVars
{
  std::vector<Movement> movement;
};

/**
 * @brief A Sample represents a measurement associated with a particular sensor.
 *
 * The Sample is associated with a measurement function that may depend on the following quantities.
 *
 * - sensor world pose, velocity, and acceleration at certain times (SE3 R^6, R^6)
 * - sensor intrinsic variable (R^{n_int})
 * - sample intrinsic varialbe (R^{n_extra})
 */
class Sample
{
public:
  virtual ~Sample();

  /**
   * @brief Size of extra variables.
   */
  virtual int n_extra() const;

  /**
   * @brief Number of measurement function residuals.
   */
  virtual int n_res() const = 0;

  /**
   * @brief Evaluate sampling function residuals.
   *
   * @param vars measurement function variables
   * @return residual vector of size n_res()
   */
  virtual Eigen::VectorXd evaluate(const SampleVars & vars) const = 0;

  /**
   * @brief Derivative w.r.t. sensor pose.
   *
   * @param n the n:th time instance.
   *
   * Returns matrix of size n_res x 6, or nullopt if h does not depend on velocity.
   */
  virtual std::optional<Eigen::MatrixXd> dh_dPS(const SampleVars & vars, int n) const;

  /**
   * @brief Derivative w.r.t. sensor velocity.
   *
   * @param n the n:th time instance.
   *
   * Returns matrix of size n_res x 6, or nullopt if h does not depend on velocity.
   */
  virtual std::optional<Eigen::MatrixXd> dh_dvS(const SampleVars & vars, int n) const;

  /**
   * @brief Derivative w.r.t. sensor acceleration.
   *
   * @param n the n:th time instance.
   *
   * Returns matrix of size n_res x 6, or nullopt if h does not depend on acceleration.
   */
  virtual std::optional<Eigen::MatrixXd> dh_daS(const SampleVars & vars, int n) const;

  /**
   * @brief Derivative w.r.t. intrinsics.
   *
   * Returns matrix of size n_res x n_int, or nullopt if h does not depend on intrinsics.
   */
  virtual std::optional<Eigen::MatrixXd> dh_dintrinsics(const SampleVars & vars) const;

  /**
   * @brief Derivative w.r.t. additional variables.
   *
   * Returns matrix of size n_additional x n_int, or nullopt if h does not depend on intrinsics.
   */
  virtual std::optional<Eigen::MatrixXd> dh_dextra(const SampleVars & vars) const;

  /**
   * @brief Number of time dependencies.
   */
  int n_times() const;

  /**
   * @brief Movement dependence times.
   */
  const std::vector<double> & times() const;

  /**
   * Access extra variables (mutable).
   */
  Eigen::VectorXd & extra();

  /**
   * Access extra variables (non-mutable).
   */
  const Eigen::VectorXd & extra() const;

protected:
  /**
   * @brief Constructor.
   *
   * @param sensor Sensor that collected the sample.
   * @param times time instances for which the sample depends on the sensor movement.
   */
  Sample(std::shared_ptr<const Sensor> sensor, const std::vector<double> & times, int n_extra = 0);

  std::shared_ptr<const Sensor> m_sensor;
  std::vector<double> m_times;

  Eigen::VectorXd m_extra;
};

}  // namespace smooth::calib

#endif  // SMOOTH__CALIB__SAMPLE_HPP_
