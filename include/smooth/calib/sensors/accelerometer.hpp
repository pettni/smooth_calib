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

#pragma once

#include "../simple_measurement.hpp"

namespace smooth::calib {

/**
 * @brief Acceleration measurement with 12 intrinsic parameters for bias, scaling, and cross
 * sensitivity.
 *  * intr[0..2]  : scaling
 *  * intr[3..5]  : bias
 *  * intr[6..11] : cross-sensitivity
 *
 */
class AccelerometerMeasurement : public SimpleMeasurement
{
public:
  /**
   * @brief Constructor.
   *
   * @param sensor Sensor that performed the measurement. Must have exactly 9 intrinsic parameters.
   * @param t_S time of measurement.
   * @param y measurement result (pixel location of landmark).
   * @param sqrt_inf square root information of measurement.
   * @param g gravity constant.
   */
  AccelerometerMeasurement(
    std::shared_ptr<const Sensor> sensor,
    double t_S            = 0,
    const VecX & y        = VecX::Zero(3),
    const MatX & sqrt_inf = MatX::Identity(3, 3),
    double g              = 9.81);

  /**
   * @brief Access acceleration.
   */
  double g() const;

  Eigen::VectorXd h(const EvalData & data) const override;
  std::optional<Eigen::MatrixXd> dh_dPS(const EvalData & data) const override;
  std::optional<Eigen::MatrixXd> dh_daS(const EvalData & data) const override;
  std::optional<Eigen::MatrixXd> dh_dintr(const EvalData & data) const override;

private:
  double m_g;
};

}  // namespace smooth::calib
