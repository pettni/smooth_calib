#pragma once

#include <tuple>

#include <smooth/optim/block.hpp>

#include <Eigen/Sparse>
#include <smooth/manifolds/any.hpp>

#include "residuals/residual.hpp"
#include "smooth/calib/data/transforms/transform.hpp"

namespace smooth::calib {

/// Fixed coordinates are determined from nonpositive prior standard deviations
/// at construction. Rebuild the problem to change the active coordinates.
class Problem
{
public:
  /// Derive all inputs from x0(), preserving variable order, types and masks.
  /// Type erasure cannot detect a different manifold of the same dimension.
  /// Free variables store X directly. Constrained variables store SubManifold<X>
  /// with an origin set by x0(). Use value_map() to access the ambient values.
  using VarVector = std::vector<AnyManifold>;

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
   * @brief Convert solution vector to expression values.
   */
  ValueMap value_map(const VarVector & x) const;

  /**
   * @brief Evaluate residual vector.
   *
   * @param x variable values.
   */
  Eigen::VectorXd operator()(const VarVector & x);

  /**
   * @brief Evaluate jacobian.
   *
   * Returns a const reference to internal variable.
   */
  const Eigen::SparseMatrix<double> & jacobian(const VarVector & x);

  /// Evaluate both outputs in one traversal. The Jacobian is borrowed until the next derivative evaluation.
  std::tuple<Eigen::VectorXd, const Eigen::SparseMatrix<double> &> value_and_jacobian(const VarVector & x);

  /// Accumulate complete residual rows in active tangent coordinates.
  void linearize(BlockAccumulator & out, const VarVector & x);

private:
  struct Impl;
  std::unique_ptr<Impl> m_impl;
};

}  // namespace smooth::calib
