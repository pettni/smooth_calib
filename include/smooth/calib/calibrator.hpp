// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <memory>

#include <Eigen/Sparse>
#include <smooth/manifold_vector.hpp>

#include "residuals/residual.hpp"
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
  Calibrator(const std::vector<std::shared_ptr<const Residual>> & residuals);

  /**
   * @brief Destructor.
   */
  ~Calibrator();

  /**
   * @brief Get initial optimization variable initial condition.
   */
  std::tuple<ManifoldVector<Eigen::VectorXd>, ManifoldVector<SO3d>, ManifoldVector<SE3d>>
  get_x0() const;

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
  std::vector<std::shared_ptr<const Residual>> m_residuals{};

  // variable manager
  VariableManager m_vm;

  // implementation does variable bookkeeping
  struct Impl;
  std::unique_ptr<Impl> m_impl;
};

}  // namespace smooth::calib
