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

#include <Eigen/Sparse>
#include <smooth/manifold_vector.hpp>

#include "residual.hpp"
#include "types.hpp"
#include "variable_manager.hpp"

namespace smooth::calib {

/**
 * @brief Calibration of sensors and extra variables.
 */
class Calibrator final
{
public:
  /**
   * @brief Construct empty Calibrator.
   */
  Calibrator();

  /**
   * @brief Construct calibrator from residuals.
   */
  Calibrator(const std::vector<std::shared_ptr<Residual>> & residuals);

  /**
   * @brief Destructor.
   */
  ~Calibrator();

  /**
   * @brief Get initial optimization variable initial condition.
   */
  std::tuple<ManifoldVector<Eigen::VectorXd>, ManifoldVector<SO3d>, ManifoldVector<SE3d>> get_x0() const;

  /**
   * @brief Evaluate calibration objective function.
   *
   * @brief Non-const because internal variable information is updated.
   */
  Eigen::VectorXd operator()(
    const ManifoldVector<Eigen::VectorXd> & x_rn,
    const ManifoldVector<SO3d> & x_so3,
    const ManifoldVector<SE3d> & x_se3);

  /**
   * @brief Evaluate Jacobian of calibration objective.
   *
   * @brief Non-const because internal variable information is updated.
   */
  Eigen::SparseMatrix<double, Eigen::RowMajor>
  J(const ManifoldVector<Eigen::VectorXd> & x_rn,
    const ManifoldVector<SO3d> & x_so3,
    const ManifoldVector<SE3d> & x_se3);

private:
  void update_variables(
    const ManifoldVector<Eigen::VectorXd> & x_rn,
    const ManifoldVector<SO3d> & x_so3,
    const ManifoldVector<SE3d> & x_se3);

  // problem data
  std::vector<std::shared_ptr<Residual>> m_residuals{};

  // variable manager
  VariableManager m_vm;

  // implementation does variable bookkeeping
  struct Impl;
  std::unique_ptr<Impl> m_impl;
};

}  // namespace smooth::calib

#endif  // SMOOTH__CALIB__CALIBRATE_HPP_
