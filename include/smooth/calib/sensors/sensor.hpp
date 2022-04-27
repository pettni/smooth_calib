// smooth_calib: Sensor Calibration for Mobile Robots
// https://github.com/pettni/smooth
//
// Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//
// Copyright (c) 2021 Petter Nilsson
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

#ifndef SMOOTH__CALIB__SENSOR_HPP_
#define SMOOTH__CALIB__SENSOR_HPP_

#include <Eigen/Core>
#include <smooth/se3.hpp>

#include <memory>
#include <optional>
#include <ranges>

namespace smooth::calib {

/**
 * @brief A sensor has a position and intrinsic parameters.
 */
class Sensor
{
public:
  virtual ~Sensor();

  /// @brief prior of var_t_BS
  double var_t_BS_prior{0};
  /// @brief Standard deviation of var_t_BS
  double var_t_BS_std{1};

  /// @brief Prior of var_P_BS
  SE3d var_P_BS_prior{smooth::SE3d::Identity()};
  /// @brief Standard deviation of var_P_BS
  Tangent<SE3d> var_P_BS_std{Tangent<SE3d>::Ones()};

  /// @brief Prior of var_t_BS
  Eigen::VectorXd var_intr_prior;
  /// @brief Standard deviation of var_intr
  Eigen::VectorXd var_intr_std;

protected:
  /**
   * @brief Constructor.
   *
   * @param name sensor identifier
   * @param n_int Number of intrinsic calibration parameters.
   */
  Sensor(std::string name, int n_int);

  std::string m_name;
};

struct Kinematics
{
  /// @brief Evaluation sensor time.
  double t_S;
  /// @brief Sensor pose.
  SE3d P_WS;
  /// @brief Sensor velocity.
  Tangent<SE3d> v_S;
  /// @brief Sensor acceleration.
  Tangent<SE3d> a_S;
};

/**
 * @brief Data for evaluating measurement functions.
 */
struct EvalData
{
  /// @brief Sensor kinematics.
  Kinematics kin;
  /// @brief Sensor intrinsics.
  Eigen::VectorXd intr;
  /// @brief Measurement variable.
  Eigen::VectorXd meas;
};

/**
 * @brief A Measurement is a function that models the sensor output.
 */
class Measurement
{
public:
  virtual ~Measurement();

  /**
   * @brief Number of measurement function outputs.
   */
  virtual int n_res() const = 0;

  /**
   * @brief Evaluate measurement function.
   *
   * @param sensor Sensor performing Measurement.
   * @param spatial measurement function variables
   * @return residual vector of size n_res()
   */
  virtual Eigen::VectorXd h(const EvalData & data) const = 0;

  /**
   * @brief Derivative w.r.t. sensor pose.
   *
   * @param sensor Sensor performing Measurement.
   * @param spatial movement of Sensor.
   *
   * @return matrix of size n_res x 6, or nullopt if h does not depend on velocity.
   */
  virtual std::optional<Eigen::MatrixXd> dh_dPS(const EvalData & spatial) const;

  /**
   * @brief Derivative w.r.t. sensor velocity.
   *
   * @param sensor Sensor performing Measurement.
   * @param spatial movement of Sensor.
   *
   * @return matrix of size n_res x 6, or nullopt if h does not depend on velocity.
   */
  virtual std::optional<Eigen::MatrixXd> dh_dvS(const EvalData & spatial) const;

  /**
   * @brief Derivative w.r.t. sensor acceleration.
   *
   * @param sensor Sensor performing Measurement.
   * @param spatial movement of Sensor.
   *
   * @return matrix of size n_res x 6, or nullopt if h does not depend on acceleration.
   */
  virtual std::optional<Eigen::MatrixXd> dh_daS(const EvalData & spatial) const;

  /**
   * @brief Derivative w.r.t. intrinsics.
   *
   * @param sensor Sensor performing Measurement.
   * @param spatial movement of Sensor.
   *
   * @return matrix of size n_res x n_int, or nullopt if h does not depend on intrinsics.
   */
  virtual std::optional<Eigen::MatrixXd> dh_dintr(const EvalData & spatial) const;

  /**
   * @brief Derivative w.r.t. additional variables.
   *
   * @param sensor Sensor performing Measurement.
   * @param vars movement of Sensor.
   *
   * @return matrix of size n_additional x n_int, or nullopt if h does not depend on intrinsics.
   */
  virtual std::optional<Eigen::MatrixXd> dh_dmeas(const EvalData & spatial) const;

public:
  /// @brief prior of var_meas
  Eigen::VectorXd var_meas_prior;
  /// @brief Standard deviation of var_meas
  Eigen::VectorXd var_meas_std;

protected:
  /**
   * @brief Constructor.
   *
   * @param n_meas Number of measurement variables.
   */
  Measurement(int n_meas = 0);
};

/**
 * @brief A Sample is the result of a Measurement from a Sensor.
 */
struct Sample
{
  /// @brief Sensor that performed measurement.
  std::shared_ptr<const Sensor> sensor;
  /// @brief Measurement function.
  std::shared_ptr<const Measurement> measurement;
  /// @brief Time of measurement.
  double t_S;
  /// @brief Measurement result.
  Eigen::VectorXd y;
  /// @brief Square root information (square root of inverse of covariance matrix) of measurement.
  Eigen::MatrixXd sqrt_inv;
};

/**
 * @brief Generate a sample from a Sensor / Measurement pair.
 *
 * @param sensor sensor that generates sample
 * @param measurement measurement function
 * @param t_S sensor sampling time
 * @param spatial_S spatial information
 * @param std standard deviation for measurement
 */
Sample sample_sensor(
  const std::shared_ptr<const Sensor> & sensor,
  const std::shared_ptr<const Measurement> & measurement,
  const Kinematics & kin,
  const Eigen::VectorXd & std);

}  // namespace smooth::calib

#endif  // SMOOTH__CALIB__SENSOR_HPP_
