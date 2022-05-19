// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <memory>

#include <Eigen/Sparse>
#include <smooth/manifold_variant.hpp>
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
  std::vector<RedVarVariant> get_x0() const;

  /**
   * @brief Evaluate calibration objective function.
   *
   * @brief Non-const because internal variable information is updated.
   */
  Eigen::VectorXd operator()(const std::vector<RedVarVariant> & x);

  /**
   * @brief Evaluate Jacobian of calibration objective.
   *
   * @brief Non-const because internal variable information is updated.
   */
  Eigen::SparseMatrix<double, Eigen::RowMajor> jacobian(const std::vector<RedVarVariant> & x);

private:
  void update_variables(const std::vector<RedVarVariant> & x);

  // problem data
  std::vector<std::shared_ptr<const Residual>> m_residuals{};

  // variable manager
  VariableManager m_vm;

  // implementation does variable bookkeeping
  struct Impl;
  std::unique_ptr<Impl> m_impl;
};

}  // namespace smooth::calib
