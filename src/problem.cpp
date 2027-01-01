#include "smooth/calib/problem.hpp"

#include <algorithm>

#include "smooth/calib/algebra/traversal.hpp"
#include "smooth/calib/utils.hpp"
#include "utils.hpp"

namespace smooth::calib {

struct Problem::Impl
{
  std::vector<std::shared_ptr<const Residual>> residual_owners;
  std::vector<const ExprBase *> res_expr_ptrs{};
  // size of jacobian
  Eigen::Index n_rows, n_cols;
  struct Variable
  {
    const VarBase * ptr;
    Eigen::VectorXi fixed_dims;
  };
  std::vector<Variable> variables;
  // map of variable ptr to first column index
  std::unordered_map<const VarBase *, Eigen::Index> var_ptr_to_col;

  /// @brief Update values
  void update_values(ValueMap & vm, const Problem::VarVector & x);
  Eigen::VectorXd residual_vector() const;

  /// @brief Initialize the variable layout and derivative seeds.
  void initialize_variables(const std::vector<std::shared_ptr<const Residual>> & residuals);

  void evaluate_derivatives(const VarVector & x);

  // Working memory
  std::vector<std::pair<Eigen::Index, const PartialExprDerivative *>> blocks;
  std::vector<Eigen::Index> columns;
  std::vector<double> values;
  ValueMap ys;
  DerivativeMap dys_das;
  Eigen::SparseMatrix<double> J;
};

Problem::Problem(const std::vector<std::shared_ptr<const Residual>> & residuals) : m_impl(std::make_unique<Impl>())
{
  m_impl->residual_owners = residuals;
  m_impl->initialize_variables(residuals);
}

Problem::Problem(const std::vector<std::shared_ptr<Residual>> & residuals) : Problem(to_const_vector(residuals)) {}

Problem::~Problem() = default;

std::size_t Problem::variable_count() const { return m_impl->variables.size(); }

Problem::State Problem::snapshot(const VarVector & x) const
{
  if (x.size() != variable_count()) { throw std::invalid_argument("Unexpected solution size"); }
  State state;
  state.m_owners = m_impl->residual_owners;
  for (std::size_t i = 0; i < x.size(); ++i) {
    const auto & var = m_impl->variables[i];
    if (!std::ranges::equal(x[i].fixed_dims(), var.fixed_dims) || x[i].m().dof() != var.ptr->dof()) {
      throw std::invalid_argument("Unexpected variable layout");
    }
    state.m_values.emplace(dynamic_cast<const ExprBase *>(var.ptr), x[i].m());
    state.m_fixed.emplace(var.ptr, var.fixed_dims);
  }
  return state;
}

Problem::VarVector Problem::x0(const State & previous) const
{
  auto x = x0();
  for (std::size_t i = 0; i < x.size(); ++i) {
    const auto & var = m_impl->variables[i];
    const auto it    = previous.m_fixed.find(var.ptr);
    if (it == previous.m_fixed.end()) { continue; }
    const auto & value = previous.m_values.at(dynamic_cast<const ExprBase *>(var.ptr));
    if (!std::ranges::equal(it->second, var.fixed_dims) || value.dof() != var.ptr->dof()) {
      throw std::logic_error("Variable layout changed between problems");
    }
    x[i] = SubManifold<AnyManifold>(x[i].m0(), value, var.fixed_dims);
  }
  return x;
}

const VarBase & Problem::variable(std::size_t index) const { return *m_impl->variables.at(index).ptr; }

Problem::VarVector Problem::x0() const
{
  const auto to_any_manif = [](const Impl::Variable & var) -> SubManifold<AnyManifold> {
    const auto prior = var.ptr->prior_val_any_manifold();
    return SubManifold<AnyManifold>(prior, prior, var.fixed_dims);
  };
  return to_vector(std::views::transform(m_impl->variables, to_any_manif));
}

ValueMap Problem::value_map(const VarVector & x) const
{
  ValueMap ys;
  m_impl->update_values(ys, x);
  return ys;
}

Eigen::VectorXd Problem::operator()(const VarVector & x)
{
  if (x.size() != m_impl->variables.size()) { throw std::logic_error("Expected one value per variable"); }

  // set ys to values from x
  m_impl->update_values(m_impl->ys, x);

  return m_impl->residual_vector();
}

Eigen::VectorXd Problem::Impl::residual_vector() const
{
  Eigen::VectorXd ret(n_rows);
  Eigen::Index row0 = 0;
  for (const auto * res : res_expr_ptrs) {
    ret.segment(row0, res->dof()) = ys.at(res).get<VecXd>();
    row0 += res->dof();
  }

  return ret;
}

std::tuple<Eigen::VectorXd, const Eigen::SparseMatrix<double> &> Problem::value_and_jacobian(const VarVector & x)
{
  const auto & J = jacobian(x);
  return {m_impl->residual_vector(), J};
}

void Problem::Impl::evaluate_derivatives(const VarVector & x)
{
  if (x.size() != variables.size()) { throw std::logic_error("Expected one value per variable"); }

  // Set variable values while retaining their derivative seeds.
  for (auto i = 0u; i < x.size(); ++i) {
    const VarBase * varptr   = variables[i].ptr;
    const ExprBase * exprptr = dynamic_cast<const ExprBase *>(varptr);
    ys.insert_or_assign(exprptr, x[i].m());
  }

  // evaluate our residuals
  recursive_evaluate(ys, dys_das, res_expr_ptrs);
}

void Problem::linearize(BlockAccumulator & out, const VarVector & x)
{
  auto & impl = *m_impl;
  impl.evaluate_derivatives(x);
  for (const auto * res : impl.res_expr_ptrs) {
    const auto & r = impl.ys.at(res).get<VecXd>();
    impl.blocks.clear();
    for (const auto & [var, block] : impl.dys_das.of(res)) {
      impl.blocks.emplace_back(impl.var_ptr_to_col.at(var), &block);
    }

    for (Eigen::Index i = 0; i < r.size(); ++i) {
      impl.columns.clear();
      impl.values.clear();
      for (const auto & [col, block] : impl.blocks) {
        const auto append = [&](const auto & row) {
          for (Eigen::Index j = 0; j < row.size(); ++j) {
            if (row[j] == 0.) { continue; }
            impl.columns.push_back(col + j);
            impl.values.push_back(row[j]);
          }
        };
        if (const auto * dense = std::get_if<PartialExprDerivative::DenseData>(&block->m_data)) {
          append(dense->row(i));
        } else {
          const auto & row = std::get<PartialExprDerivative::SparseData>(block->m_data).rows[static_cast<std::size_t>(i)];
          if (row) { append(*row); }
        }
      }
      out.add_row(r[i], impl.values, impl.columns);
    }
  }
}

const Eigen::SparseMatrix<double> & Problem::jacobian(const VarVector & x)
{
  m_impl->evaluate_derivatives(x);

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
  } else {
    m_impl->J.coeffs().setZero();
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
    const VarBase * varptr   = variables[i].ptr;
    const ExprBase * exprptr = dynamic_cast<const ExprBase *>(varptr);
    vm.insert_or_assign(exprptr, x[i].m());
  }

  recursive_evaluate(vm, {}, res_expr_ptrs);
}

void Problem::Impl::initialize_variables(const std::vector<std::shared_ptr<const Residual>> & residuals)
{
  const auto f_get_ptr = [](const std::shared_ptr<const Residual> & res) -> const ExprBase * { return res.get(); };
  res_expr_ptrs        = to_vector(residuals | std::views::transform(f_get_ptr));
  const auto var_set   = collect_variables(res_expr_ptrs);

  n_cols = 0;
  for (const auto * var_ptr : var_set) {
    const auto & sigma = var_ptr->prior_std();
    if (sigma.size() != var_ptr->dof() || sigma.hasNaN()) {
      throw std::invalid_argument("Invalid variable coordinate mask");
    }
    const auto dims     = std::views::iota(Eigen::Index{0}, var_ptr->dof());
    const auto is_fixed = [&](Eigen::Index i) { return sigma(i) <= 0; };
    Eigen::VectorXi fixed_dims(std::ranges::count_if(dims, is_fixed));
    std::ranges::copy(dims | std::views::filter(is_fixed), fixed_dims.begin());
    const auto active_dof = var_ptr->dof() - fixed_dims.size();
    variables.push_back({var_ptr, std::move(fixed_dims)});

    auto & derivative = dys_das.of(dynamic_cast<const ExprBase *>(var_ptr));
    if (active_dof == 0) { continue; }
    Eigen::MatrixXd seed = Eigen::MatrixXd::Zero(var_ptr->dof(), active_dof);
    Eigen::Index col     = 0;
    for (auto dim : dims) {
      if (!is_fixed(dim)) { seed(dim, col++) = 1.; }
    }
    derivative.try_emplace(var_ptr, seed);
    var_ptr_to_col.emplace(var_ptr, n_cols);
    n_cols += active_dof;
  }

  n_rows = std::accumulate(
    residuals.begin(), residuals.end(), 0, [](Eigen::Index i, const auto & ptr) { return i + ptr->dof(); });
}

}  // namespace smooth::calib
