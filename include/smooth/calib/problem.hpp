#pragma once

#include <optional>
#include <tuple>
#include <unordered_map>

#include <smooth/optim/block.hpp>

#include <Eigen/Sparse>
#include <smooth/manifolds/any.hpp>

#include "residuals/residual.hpp"
#include "smooth/calib/data/transforms/transform.hpp"

namespace smooth::calib {

class VarBase;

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

  /// Variable-only snapshot. Keeps the graph alive so identities cannot be reused.
  class State
  {
  public:
    const ValueMap & values() const & { return m_values; }
    const ValueMap & values() const && = delete;

  private:
    friend class Problem;
    friend class FactorWindow;
    std::vector<std::shared_ptr<const Residual>> m_owners;
    ValueMap m_values;
    struct Layout
    {
      Eigen::VectorXi fixed;
      std::optional<AnyManifold> constrained;
    };
    std::unordered_map<const VarBase *, Layout> m_layout;
  };

  /// Capture a solution derived from this instance's x0(). Preserve the order
  /// and manifold types. The type-erased vector cannot detect permutations
  /// or a different manifold of the same dimension.
  State snapshot(const VarVector & x) const;

  /// Warm start shared variables by identity. New variables use their initial values.
  VarVector x0(const State & previous) const;

  std::size_t variable_count() const;

  /// Variable identity for an entry of x0(). Borrowed for the lifetime of the problem.
  const VarBase & variable(std::size_t index) const;

  /// Sorted fixed tangent indices for an entry of x0().
  const Eigen::VectorXi & fixed_dims(std::size_t index) const;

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
