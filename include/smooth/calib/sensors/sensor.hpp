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
   * @brief Number of intrinsic parameters
   */
  int n_int() const { return m_n_int; }

  /**
   * @brief Intrinsics (mutable).
   */
  Eigen::VectorXd & intrinsics() { return m_intrinsics; }

  /**
   * @brief Intrinsics (non-mutable).
   */
  const Eigen::VectorXd & intrinsics() const { return m_intrinsics; }

  /**
   * @brief Selected intrinsics (mutable).
   */
  Eigen::VectorXd & intrinsics_select() { return m_intrinsics; }

  /**
   * @brief Selected intrinsics (non-mutable).
   */
  const Eigen::VectorXd & intrinsics_select() const { return m_intrinsics; }

protected:
  /**
   * @brief Constructor.
   *
   * @param n_int Number of intrinsic calibration parameters.
   */
  Sensor(int n_int);

  // SIZES
  int m_n_int{0};  // number of intrinsic parameters

  // INTRINSIC CALIBRATION
  Eigen::VectorXd m_intrinsics{};
  Eigen::VectorX<bool> m_intrinsics_select{};

  // EXTRINSIC CALIBRATION
  double m_t_WB{0};
  smooth::SE3d m_P_WB{smooth::SE3d::Identity()};
};

}  // namespace smooth::calib

#endif  // SMOOTH__CALIB__SENSOR_HPP_
