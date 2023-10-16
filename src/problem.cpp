#include "smooth/calib/problem.hpp"

#include "smooth/calib/algebra/traversal.hpp"
#include "smooth/calib/utils.hpp"
#include "utils.hpp"

namespace smooth::calib {

struct Problem::Impl
{
  // residuals
  std::vector<const ExprBase *> res_expr_ptrs{};
  // size of jacobian
  Eigen::Index n_rows, n_cols;
  // variables
  std::vector<const VarBase *> var_ptrs{};
  // map of variable ptr to first column index
  std::unordered_map<const VarBase *, Eigen::Index> var_ptr_to_col;

  /// @brief Update values
  void update_values(ValueMap & vm, const Problem::VarVector & x);

  /// @brief Call this after updating residuals, or their variables.
  void update_variables(const std::vector<std::shared_ptr<const Residual>> & residuals);

  // Working memory
  ValueMap ys;
  DerivativeMap dys_das;
  Eigen::SparseMatrix<double> J;
};

Problem::Problem(const std::vector<std::shared_ptr<const Residual>> & residuals) : m_impl(std::make_unique<Impl>())
{
  m_impl->update_variables(residuals);
}

Problem::Problem(const std::vector<std::shared_ptr<Residual>> & residuals) : Problem(to_const_vector(residuals)) {}

Problem::~Problem() = default;

Problem::VarVector Problem::x0() const
{
  // x[i] corresponds to var_ptrs[i]
  const auto to_any_manif = [](const VarBase * varptr) -> SubManifold<AnyManifold> {
    const auto & std           = varptr->prior_std();
    const auto is_nonpositive  = [&](auto i) { return std(i) <= 0; };
    const auto num_nonpositive = std::ranges::count_if(std::views::iota(0, std.size()), is_nonpositive);
    Eigen::VectorXi fixed_dims = Eigen::VectorXi::Zero(num_nonpositive);
    std::ranges::copy(std::views::iota(0, std.size()) | std::views::filter(is_nonpositive), fixed_dims.begin());
    return SubManifold<AnyManifold>(varptr->prior_val_any_manifold(), varptr->prior_val_any_manifold(), fixed_dims);
  };
  return to_vector(std::views::transform(m_impl->var_ptrs, to_any_manif));
}

ValueMap Problem::value_map(const VarVector & x) const
{
  ValueMap ys;
  m_impl->update_values(ys, x);
  return ys;
}

Eigen::VectorXd Problem::operator()(const VarVector & x)
{
  if (x.size() != m_impl->var_ptrs.size()) { throw std::logic_error("Expected x.size() == var_ptrs.size()"); }

  // set ys to values from x
  m_impl->update_values(m_impl->ys, x);

  // pack results into output
  Eigen::VectorXd ret(m_impl->n_rows);
  Eigen::Index row0 = 0;
  for (const auto * res : m_impl->res_expr_ptrs) {
    ret.segment(row0, res->dof()) = m_impl->ys.at(res).get<VecXd>();
    row0 += res->dof();
  }

  return ret;
}

const Eigen::SparseMatrix<double> & Problem::jacobian(const VarVector & x)
{
  // set ys to values from x, and dys_das to Identity
  for (auto i = 0u; i < x.size(); ++i) {
    const VarBase * varptr   = m_impl->var_ptrs[i];
    const ExprBase * exprptr = dynamic_cast<const ExprBase *>(varptr);
    m_impl->ys.insert_or_assign(exprptr, x[i].m());

    m_impl->dys_das.of(exprptr).set_zero();
    m_impl->dys_das.of(exprptr).wrt(varptr).set_identity();
  }

  // evaluate our residuals
  recursive_evaluate(m_impl->ys, m_impl->dys_das, m_impl->res_expr_ptrs);

  // resize
  if (m_impl->J.rows() != m_impl->n_rows || m_impl->J.cols() != m_impl->n_cols) {
    m_impl->J.resize(m_impl->n_rows, m_impl->n_cols);

    // TODO: can we figure out exactly when we need to reallocate?
    Eigen::VectorXi nnz = Eigen::VectorXi::Zero(m_impl->J.cols());
    for (const auto & res_expr_ptr : m_impl->res_expr_ptrs) {
      for (const auto & [var_ptr, block] : m_impl->dys_das.of(res_expr_ptr)) {
        const auto col0 = m_impl->var_ptr_to_col.at(var_ptr);
        nnz.segment(col0, block.cols()) += Eigen::VectorXi::Constant(block.cols(), static_cast<int>(block.nnz_rows()));
      }
    }
    m_impl->J.reserve(nnz);
  }

  // set zero
  if (m_impl->J.isCompressed()) {
    m_impl->J.coeffs().setZero();
  } else {
    m_impl->J.setZero();
  }

  Eigen::Index row0 = 0;
  for (const auto & res_expr_ptr : m_impl->res_expr_ptrs) {
    for (const auto & [var_ptr, block] : m_impl->dys_das.of(res_expr_ptr)) {
      const auto col0 = m_impl->var_ptr_to_col.at(var_ptr);
      if (std::holds_alternative<PartialExprDerivative::DenseData>(block.m_data)) {
        block_add(m_impl->J, row0, col0, std::get<PartialExprDerivative::DenseData>(block.m_data));
      } else if (std::holds_alternative<PartialExprDerivative::SparseData>(block.m_data)) {
        const auto & mat = std::get<PartialExprDerivative::SparseData>(block.m_data);
        for (auto row = 0u; row < mat.rows.size(); ++row) {
          if (mat.rows[row].has_value()) { block_add(m_impl->J, row0 + row, col0, mat.rows[row].value().transpose()); }
        }
      } else {
        throw std::runtime_error("Invalid alternative");
      }
    }
    row0 += res_expr_ptr->dof();
  }

  m_impl->J.makeCompressed();

  return m_impl->J;
}

void Problem::Impl::update_values(ValueMap & vm, const Problem::VarVector & x)
{
  for (auto i = 0u; i < x.size(); ++i) {
    const VarBase * varptr   = var_ptrs[i];
    const ExprBase * exprptr = dynamic_cast<const ExprBase *>(varptr);
    vm.insert_or_assign(exprptr, x[i].m());
  }

  recursive_evaluate(vm, {}, res_expr_ptrs);
}

void Problem::Impl::update_variables(const std::vector<std::shared_ptr<const Residual>> & residuals)
{
  const auto f_get_ptr = [](const std::shared_ptr<const Residual> & res) -> const ExprBase * { return res.get(); };
  res_expr_ptrs        = to_vector(residuals | std::views::transform(f_get_ptr));
  const auto var_set   = collect_variables(res_expr_ptrs);

  Eigen::Index col0 = 0;

  // update var_ptr_to_col
  var_ptr_to_col.clear();
  for (const auto * var_ptr : var_set) {
    var_ptrs.push_back(var_ptr);
    var_ptr_to_col[var_ptr] = col0;
    col0 += var_ptr->dof();
  }

  n_rows = std::accumulate(
    residuals.begin(), residuals.end(), 0, [](Eigen::Index i, const auto & ptr) { return i + ptr->dof(); });
  n_cols =
    std::accumulate(var_set.begin(), var_set.end(), 0, [](Eigen::Index i, const auto & ptr) { return i + ptr->dof(); });
}

}  // namespace smooth::calib
