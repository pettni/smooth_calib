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

#include <Eigen/Core>
#include <smooth/se3.hpp>

#include <memory>
#include <optional>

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

  /// @brief Get sensor name
  std::string name() const;

protected:
  /**
   * @brief Constructor.
   *
   * @param name sensor identifier
   * @param n_intr Number of intrinsic calibration parameters.
   */
  Sensor(std::string name, int n_intr);

  std::string m_name;
};

}  // namespace smooth::calib
