// Copyright (C) 2023 Petter Nilsson. MIT License.

#include "smooth/calib/algebra/exprs/derivative.hpp"

#include <cassert>
#include <optional>
#include <variant>

#include <Eigen/Core>

#include "smooth/calib/algebra/exprs/expr_base.hpp"
#include "smooth/calib/algebra/exprs/var_base.hpp"

namespace smooth::calib {

// PartialExprDerivative

PartialExprDerivative::PartialExprDerivative(Eigen::Index n_rows, Eigen::Index n_cols, bool row_sparse)
{
  if (row_sparse) {
    m_data = SparseData{
      .rows   = std::vector<std::optional<Eigen::VectorXd>>{static_cast<std::size_t>(n_rows), std::nullopt},
      .n_cols = n_cols,
    };
  } else {
    m_data = Eigen::MatrixXd::Zero(n_rows, n_cols);
  }
}

PartialExprDerivative::operator Eigen::MatrixXd() const
{
  if (is_sparse()) {
    const auto & sp     = std::get<SparseData>(m_data);
    Eigen::MatrixXd ret = Eigen::MatrixXd::Zero(static_cast<Eigen::Index>(sp.rows.size()), sp.n_cols);
    for (auto i = 0u; const auto & row : sp.rows) {
      if (row.has_value()) { ret.row(i) = row.value(); }
      ++i;
    }
    return ret;
  }
  return std::get<DenseData>(m_data);
}

Eigen::MatrixXd PartialExprDerivative::mat() const { return Eigen::MatrixXd(*this); }

bool PartialExprDerivative::is_sparse() const { return std::holds_alternative<SparseData>(m_data); }

Eigen::Index PartialExprDerivative::rows() const
{
  if (is_sparse()) { return static_cast<Eigen::Index>(std::get<SparseData>(m_data).rows.size()); }
  return std::get<DenseData>(m_data).rows();
}

/**
 * @brief Number of columns in matrix.
 */
Eigen::Index PartialExprDerivative::cols() const
{
  if (is_sparse()) { return std::get<SparseData>(m_data).n_cols; }
  return std::get<DenseData>(m_data).cols();
}

/**
 * @brief Set to identity.
 */
void PartialExprDerivative::set_identity() { m_data = Eigen::MatrixXd::Identity(rows(), cols()); }

Eigen::Index PartialExprDerivative::nnz_rows() const
{
  if (is_sparse()) {
    const auto & sp = std::get<SparseData>(m_data);
    return std::count_if(sp.rows.begin(), sp.rows.end(), [](const auto & x) { return x.has_value(); });
  } else {
    return std::get<DenseData>(m_data).rows();
  }
}

void PartialExprDerivative::set_zero(bool deallocate)
{
  if (std::holds_alternative<DenseData>(m_data)) {
    std::get<DenseData>(m_data).setZero();
  } else {
    auto & row_sparse = std::get<SparseData>(m_data);
    for (auto i = 0u; i < row_sparse.rows.size(); ++i) {
      if (deallocate) { row_sparse.rows[i] = std::nullopt; }
      if (row_sparse.rows[i].has_value()) { row_sparse.rows[i]->setZero(); }
    }
  }
}

void PartialExprDerivative::add_to_row(std::size_t i, Eigen::Ref<const Eigen::VectorXd> val)
{
  if (std::holds_alternative<DenseData>(m_data)) {
    std::get<DenseData>(m_data).row(static_cast<Eigen::Index>(i)) += val;
  } else {
    auto & row_sparse = std::get<SparseData>(m_data);
    if (!row_sparse.rows[i].has_value()) { row_sparse.rows[i] = Eigen::VectorXd::Zero(row_sparse.n_cols); }
    row_sparse.rows[i].value() += val;
  }
}

// ExprDerivative

ExprDerivative::ExprDerivative(Eigen::Index dof) : m_dof(dof) {}

void ExprDerivative::set_zero(bool deallocate)
{
  for (auto & [ptr, pder] : *this) { pder.set_zero(deallocate); }
}

PartialExprDerivative & ExprDerivative::wrt(const VarBase * var, bool prefer_sparse)
{
  if (!contains(var)) { insert({var, PartialExprDerivative{m_dof, var->dof(), prefer_sparse}}); }
  return this->at(var);
}

// ExprDerivativeMap

ExprDerivative & ExprDerivativeMap::of(const ExprBase * x_ptr)
{
  if (!contains(x_ptr)) { insert({x_ptr, ExprDerivative(x_ptr->dof())}); }
  return at(x_ptr);
}

void ExprDerivativeMap::add_with_chain_rule(
  ExprDerivative & dx_das, const ExprBase * y_ptr, const Eigen::MatrixXd & dx_dy) const
{
  if (dx_das.m_dof != dx_dy.rows()) { throw std::runtime_error("Invalid size of dx_dy"); }
  for (const auto & [a_ptr, dy_da] : this->at(y_ptr)) {
    if (dy_da.is_sparse()) { throw std::runtime_error("Can not left-multiply a row-sparse representation"); }
    if (dy_da.rows() != y_ptr->dof()) { throw std::runtime_error("Invalid size of dy_da"); }
    const auto & dy_da_mat = std::get<PartialExprDerivative::DenseData>(dy_da.m_data);
    auto & dx_da = dx_das.try_emplace(a_ptr, dx_das.m_dof, dy_da.cols()).first->second;
    dx_da += dx_dy * dy_da_mat;
  }
}

void ExprDerivativeMap::add_with_chain_rule_row(
  ExprDerivative & dx_das, const ExprBase * y_ptr, Eigen::Index row, const Eigen::VectorXd & dx_dy_row) const
{
  for (const auto & [a_ptr, dy_da] : this->at(y_ptr)) {
    if (dy_da.is_sparse()) { throw std::runtime_error("Can not left-multiply a row-sparse representation"); }
    auto & dx_da = dx_das.try_emplace(a_ptr, dx_das.m_dof, dy_da.cols(), true).first->second;
    dx_da.add_to_row(
      static_cast<std::size_t>(row),
      dx_dy_row.reshaped().transpose() * std::get<PartialExprDerivative::DenseData>(dy_da.m_data));
  }
}

}  // namespace smooth::calib
