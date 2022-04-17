// smooth_calib: Sensor Calibration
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

#include <optional>

namespace smooth::calib {

class Sensor
{
public:
  /**
   * @brief Virtual destructor.
   */
  virtual ~Sensor();

  /**
   * @brief Number of residuals.
   */
  virtual int n_res() const = 0;

  /**
   * @brief Number of intrinsic parameters.
   */
  virtual int n_int() const { return 0; };

  /**
   * @brief Measurement function.
   *
   * \f[
   *   h : \mathbb{SE}(3) \times \mathbb{R}^6 \times \mathbb{R}^6 \times
   * \mathbb{R}^{n_{int}} \rightarrow \mathbb{R}^{n_{res}}. \f]
   */
  virtual Eigen::VectorXd
  h(const smooth::SE3d &,
    const Eigen::Vector<double, 6> &,
    const Eigen::Vector<double, 6> &) const = 0;

  /**
   * @brief Derivative w.r.t. sensor pose.
   *
   * Returns nullopt if h does not depend on sensor pose.
   */
  virtual std::optional<Eigen::MatrixXd> dh_dPS() const { return std::nullopt; };

  /**
   * @brief Derivative w.r.t. sensor velocity.
   *
   * Returns nullopt if h does not depend on sensor velocity.
   */
  virtual std::optional<Eigen::MatrixXd> h_dvS() const { return std::nullopt; };

  /**
   * @brief Derivative w.r.t. sensor acceleration.
   * j
   * Returns nullopt if h does not depend on sensor acceleration.
   */
  virtual std::optional<Eigen::MatrixXd> h_daS() const { return std::nullopt; };

protected:
  Sensor();

  // INTRINSIC CALIBRATION
  Eigen::VectorXd m_intrinsics;
};

}  // namespace smooth::calib

#endif  // SMOOTH__CALIB__SENSOR_HPP_
