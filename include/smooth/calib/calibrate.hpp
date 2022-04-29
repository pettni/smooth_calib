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

#ifndef SMOOTH__CALIB__CALIBRATE_HPP_
#define SMOOTH__CALIB__CALIBRATE_HPP_

#include <memory>

#include <smooth/manifold_vector.hpp>

#include "sensors/sensor.hpp"

namespace smooth::calib {

static constexpr int kSplineDeg        = 5;
static constexpr double kSplineDt      = 0.1;

/**
 * @brief Calibrator.
 */
class Calibrator final
{
public:
  using Variables =
    std::tuple<ManifoldVector<Eigen::VectorXd>, ManifoldVector<SO3d>, ManifoldVector<SE3d>>;

  /**
   * @brief Construct empty Calibrator.
   */
  Calibrator();

  /**
   * @brief Construct calibrator from samples.
   */
  Calibrator(const std::vector<Sample> & samples);

  /**
   * @brief Destructor.
   */
  ~Calibrator();

  /**
   * @brief Add sample to Calibrator.
   *
   * @note This invalidates previous variables, residuals, and Jacobians.
   */
  void add_sample(const Sample & sample);

  /**
   * @brief Get initial optimization variable initial condition.
   *
   * @brief Non-const because internal variable information is re-computed.
   */
  Variables get_x0();

  /**
   * @brief Evaluate calibration objective function.
   */
  Eigen::VectorXd operator()(const Variables & x) const;

  /**
   * @brief Evaluate Jacobian of calibration objective.
   */
  Eigen::SparseMatrix<double, Eigen::RowMajor> J(const Variables & x) const;

private:
  // problem data
  std::vector<Sample> m_samples{};

  // implementation does variable bookkeeping
  struct Impl;
  std::unique_ptr<Impl> m_pimpl;
};

}  // namespace smooth::calib

#endif  // SMOOTH__CALIB__CALIBRATE_HPP_
