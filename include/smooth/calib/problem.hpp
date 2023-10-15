#pragma once

#include <Eigen/Sparse>

#include "manifolds/any.hpp"
#include "residuals/residual.hpp"
#include "smooth/calib/data/transforms/transform.hpp"
#include "smooth/calib/manifolds/submanifold.hpp"

namespace smooth::calib {

class Problem
{
public:
  // Variable type.
  using VarVector = std::vector<SubManifold<AnyManifold>>;

  /**
   * @brief Create a problem with residuals.
   */
  Problem(const std::vector<std::shared_ptr<const Residual>> & residuals);

  /**
   * @brief Create a problem with residuals.
   */
  Problem(const std::vector<std::shared_ptr<Residual>> & residuals);

  /**
   * @brief Destructor.
   */
  ~Problem();

  /**
   * @brief Get initial solution vector.
   */
  VarVector x0() const;

  /**
   * @brief Evaluate residual vector.
   *
   * @param x variable values.
   */
  Eigen::VectorXd operator()(const VarVector & x);

  /**
   * @brief Evaluate jacobian.
   */
  Eigen::SparseMatrix<double, Eigen::RowMajor> jacobian(const VarVector & x);

private:
  struct Impl;
  std::unique_ptr<Impl> m_impl;
};

}  // namespace smooth::calib
