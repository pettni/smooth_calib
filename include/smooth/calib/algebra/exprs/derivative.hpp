// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include <cassert>
#include <optional>
#include <variant>

#include <Eigen/Core>

namespace smooth::calib {

// forward declarations
class VarBase;
class ExprBase;

/**
 * @brief Partial derivative dx/da of an expression x w.r.t. a variable a.
 *
 * Two storage methods are supported:
 *  - Dense: A regular nxm dense matrix.
 *  - Row sparse: Store n optional rows of size m. If a row is not present it is assumed to be zero.
 */
struct PartialExprDerivative
{
  /**
   * @brief Create a zero-valued PartialExprDerivative.
   *
   * @param n_rows number of rows
   * @param n_cols number of cols
   * @param row_sparse if true use row-sparse storage.
   */
  PartialExprDerivative(Eigen::Index n_rows, Eigen::Index n_cols, bool row_sparse = false);

  /**
   * @brief Create from full matrix.
   */
  template<typename Derived>
  PartialExprDerivative(const Eigen::MatrixBase<Derived> & m) : m_data(Eigen::MatrixXd(m))
  {}

  /**
   * @brief Create Identity matrix.
   */
  static PartialExprDerivative Identity(Eigen::Index n)
  {
    return PartialExprDerivative(Eigen::MatrixXd::Identity(n, n));
  }

  /**
   * @brief Convert to regular matrix.
   *
   * @note Implies a copy and loses any sparseness.
   */
  operator Eigen::MatrixXd() const;

  /**
   * @brief Convert to regular matrix.
   *
   * @note Implies a copy and loses any sparseness.
   */
  Eigen::MatrixXd mat() const;

  /**
   * @brief Return true if a row-sparse representation.
   */
  bool is_sparse() const;

  /**
   * @brief Number of rows in matrix.
   */
  Eigen::Index rows() const;

  /**
   * @brief Number of columns in matrix.
   */
  Eigen::Index cols() const;

  /**
   * @brief Set to identity.
   */
  void set_identity();

  /**
   * @brief Number of non-zero rows.
   */
  Eigen::Index nnz_rows() const;

  /**
   * @brief Set partial derivative to zero.
   *
   * @param deallocate remove all rows (rather than just setting them to zero).
   */
  void set_zero(bool deallocate = false);

  /**
   * @brief Access i:th row (mutable).
   *
   * If the row doesn't exist it is initialized with zeros.
   *
   * @param i row index
   * @param val row value
   */
  void add_to_row(std::size_t i, Eigen::Ref<const Eigen::VectorXd> val);

  /**
   * @brief Set value of PartialExprDerivative to matrix.
   *
   * @param m matrix value.
   *
   * @note Changes storage format to dense.
   */
  template<typename Derived>
  PartialExprDerivative & operator=(const Eigen::MatrixBase<Derived> & m)
  {
    m_data = DenseData{m};
    return *this;
  }

  /**
   * @brief Set value of PartialExprDerivative to matrix.
   *
   * @param m matrix value.
   *
   * @note Changes storage format to dense.
   */
  template<typename Derived>
  PartialExprDerivative & operator+=(const Eigen::MatrixBase<Derived> & m)
  {
    if (std::holds_alternative<DenseData>(m_data)) {
      std::get<DenseData>(m_data) += m;
    } else {
      throw std::runtime_error("Can not += SparseData");
    }
    return *this;
  }

  /// @brief Dense storage
  using DenseData = Eigen::MatrixXd;

  /// @brief Row-sparse storage
  struct SparseData
  {
    /// @brief Rows of the derivative. nullopt indicates a zero-valued row.
    std::vector<std::optional<Eigen::VectorXd>> rows{};
    /// @brief Number of columns in matrix.
    Eigen::Index n_cols{};
  };

  /// @brief Storage
  std::variant<DenseData, SparseData> m_data{};
};

/**
 * @brief Total derivative dx/das of an expression x w.r.t. all dependent variables as.
 */
struct ExprDerivative : public std::unordered_map<const VarBase *, PartialExprDerivative>
{
  /**
   * @brief Create total derivative.
   *
   * @param dof degrees of freedom of expression x.
   */
  ExprDerivative(Eigen::Index dof);

  /**
   * @brief Set derivative to zero.
   *
   * @param deallocate remove all rows (rather than just setting them to zero).
   *
   * To remove all partial derivatives use clear()
   */
  void set_zero(bool deallocate = false);

  /**
   * @brief Access partial derivative w.r.t. given variable (mutable).
   *
   * If partial derivative doesn't exist it is zero-initialized.
   *
   * @param var dependent variable
   * @param prefer_sparse create a row-sparse partial derivative if one doesn't exist
   */
  PartialExprDerivative & wrt(const VarBase * var, bool prefer_sparse = false);

  /// @brief Degrees of freedom of dependent variable x.
  Eigen::Index m_dof{};
};

/**
 * @brief A collection of total expression derivatives dxs/das for multiple expressions.
 */
struct ExprDerivativeMap : public std::unordered_map<const ExprBase *, ExprDerivative>
{
  /**
   * @brief Get derivative of an expression.
   */
  ExprDerivative & of(const ExprBase * x_ptr);

  /**
   * @brief Add additional partial derivatives to dx/das obtained through dx/dy and dy/das.
   *
   * @param[in, out] dx_das derivative of x w.r.t. variables
   * @param[in] y_ptr expression pointer to variable y.
   * @param[in] dx_dy partial derivative of x w.r.t. y.
   *
   * The derivative dx/das is updated by calculating dx/das = dx/dy * dy/das for all dy/das
   * in the ExprDerivativeMap. The result is _added_ to dx/das.
   *
   * @note Call set_zero() on dx_das before calling this function if computing a fresh derivative.
   */
  void add_with_chain_rule(ExprDerivative & dx_das, const ExprBase * y_ptr, const Eigen::MatrixXd & dx_dy) const;

  /**
   * @brief Add additional partial derivative row to dx/das obtained through dx/dy and dy/das.
   *
   * @param[in, out] dx_das derivative of x w.r.t. variables
   * @param[in] y_ptr expression pointer to variable y.
   * @param[in] row row index
   * @param[in] dx_dy_row row of partial derivative of x w.r.t. y.
   *
   * The derivative dx/das is updated by calculating dx/das = dx/dy * dy/das for all dy/das
   * in the ExprDerivativeMap. The result is _added_ to row 'row' of dx/das.
   *
   * @note Call set_zero() on dx_das before calling this function if computing a fresh derivative.
   */
  void add_with_chain_rule_row(
    ExprDerivative & dx_das, const ExprBase * y_ptr, Eigen::Index row, const Eigen::VectorXd & dx_dy_row) const;
};

}  // namespace smooth::calib
