// Copyright (C) 2027 Petter Nilsson. MIT License.

#include "smooth/calib/marginalization.hpp"

#include <cmath>
#include <unordered_map>

#include <Eigen/QR>

namespace smooth::calib {
namespace {

struct Anchor
{
  RetainedVariable binding;
  const ExprBase * expr;
  AnyManifold reference;
  MatXd weights;
  Eigen::VectorXi fixed;
};

class JointPrior final : public Residual
{
public:
  JointPrior(std::vector<Anchor> anchors, VecXd offset) : m_anchors(std::move(anchors)), m_offset(std::move(offset))
  {
    for (const auto & a : m_anchors) { register_static_dep(a.expr); }
  }

  Eigen::Index dof() const override { return m_offset.size(); }

private:
  void eval_impl(VecXd & r, MaybeRef<Der> dr, const ValueMap & ys, MaybeRef<const DerivativeMap> ds) const override
  {
    r = m_offset;
    if (dr) { dr->get().set_zero(); }
    for (const auto & a : m_anchors) {
      const auto & sigma = a.binding.variable()->prior_std();
      if (sigma.size() != a.fixed.size() || ((sigma.array() <= 0).cast<int>() != a.fixed.array()).any()) {
        throw std::logic_error("Coordinate mask changed after marginalization");
      }
      const VecXd e = ys.at(a.expr).rminus(a.reference);
      r.noalias() += a.weights * e;
      if (dr) { ds->get().add_with_chain_rule(dr->get(), a.expr, a.weights * a.binding.jacobian(e)); }
    }
  }

  std::vector<Anchor> m_anchors;
  VecXd m_offset;
};

struct Reduction
{
  MatXd A;
  VecXd b;
  double constant;
  Eigen::Index eliminated_rank;
};

Reduction reduce(MatXd J, const VecXd & residual, Eigen::Index nold, double tolerance)
{
  const Eigen::Index nkeep = J.cols() - nold;
  if (!J.allFinite() || !residual.allFinite()) { throw std::invalid_argument("Nonfinite linearization"); }
  // Normalize before projection so cancellation of a gauge direction cannot
  // promote its roundoff residual to an informative column.
  VecXd scales(J.cols());
  for (Eigen::Index j = 0; j < J.cols(); ++j) {
    scales[j] = J.col(j).stableNorm();
    if (!std::isfinite(scales[j])) { throw std::overflow_error("Unrepresentable column norm"); }
    if (scales[j] > 0) { J.col(j) /= scales[j]; }
  }
  MatXd aug(J.rows(), nkeep + 1);
  aug.leftCols(nkeep)  = J.rightCols(nkeep);
  aug.col(nkeep)       = residual;
  Eigen::Index removed = 0;
  if (nold && J.rows()) {
    Eigen::ColPivHouseholderQR<MatXd> qr(J.leftCols(nold));
    qr.setThreshold(tolerance);
    removed = qr.rank();
    qr.householderQ().adjoint().applyThisOnTheLeft(aug);
  }
  auto remaining = aug.bottomRows(J.rows() - removed);
  if (!remaining.rows() || !nkeep) { return {{}, {}, remaining.col(nkeep).squaredNorm(), removed}; }
  // Drop individually cancelled columns too. A later elimination would otherwise
  // normalize their roundoff to unit length and remove real information.
  for (Eigen::Index j = 0; j < nkeep; ++j) {
    if (remaining.col(j).norm() <= tolerance) { remaining.col(j).setZero(); }
  }
  Eigen::ColPivHouseholderQR<MatXd> qr(remaining.leftCols(nkeep));
  if (qr.maxPivot() <= tolerance) { return {{}, {}, remaining.col(nkeep).squaredNorm(), removed}; }
  qr.setThreshold(tolerance / qr.maxPivot());
  const auto rank = qr.rank();
  const VecXd rhs = qr.householderQ().adjoint() * remaining.col(nkeep);
  const MatXd R   = qr.matrixR().topRows(rank).triangularView<Eigen::Upper>();
  return {
    R * qr.colsPermutation().transpose() * scales.tail(nkeep).asDiagonal(),
    rhs.head(rank),
    rhs.tail(rhs.size() - rank).squaredNorm(),
    removed};
}

}  // namespace

Marginalization marginalize(
  Problem & absorbed,
  const Problem::State & point,
  const std::vector<RetainedVariable> & retained,
  double rank_tolerance)
{
  if (!(rank_tolerance > 0 && rank_tolerance < 1)) { throw std::invalid_argument("Expected rank tolerance in (0,1)"); }
  std::unordered_map<const VarBase *, const RetainedVariable *> keep;
  for (const auto & binding : retained) {
    if (!keep.emplace(binding.variable(), &binding).second) {
      throw std::invalid_argument("Duplicate retained variable");
    }
  }
  auto x = absorbed.x0(point);
  std::vector<Anchor> anchors;
  std::vector<Eigen::Index> old, live;
  Eigen::Index column = 0;
  for (std::size_t i = 0; i < x.size(); ++i) {
    const auto & var   = absorbed.variable(i);
    const auto * expr  = dynamic_cast<const ExprBase *>(&var);
    const auto & value = point.values().at(expr);
    const auto & fixed = absorbed.fixed_dims(i);
    if (value.dof() != var.dof()) { throw std::invalid_argument("Variable dimension mismatch"); }
    Eigen::VectorXi mask = Eigen::VectorXi::Zero(var.dof());
    for (auto d : fixed) { mask[d] = 1; }
    if (var.prior_std().size() != mask.size() || ((var.prior_std().array() <= 0).cast<int>() != mask.array()).any()) {
      throw std::logic_error("Rebuild the problem after changing a coordinate mask");
    }

    const auto found = keep.find(&var);
    auto & dest      = found == keep.end() ? old : live;
    for (Eigen::Index j = 0; j < x[i].dof(); ++j) { dest.push_back(column++); }
    if (found == keep.end()) { continue; }
    if (x[i].dof()) {
      MatXd lift;
      if (fixed.size()) {
        // At the anchor, the lifted weights must satisfy W dr_m = A.
        PartialExprDerivative seed(var.dof(), x[i].dof());
        var.constrained_value(x[i], &seed);
        const MatXd D = seed.mat();
        Eigen::ColPivHouseholderQR<MatXd> qr(D);
        qr.setThreshold(rank_tolerance);
        if (qr.rank() != D.cols()) { throw std::domain_error("Singular constrained tangent map"); }
        lift = qr.solve(MatXd::Identity(D.rows(), D.rows()));
      }
      anchors.push_back({*found->second, expr, value, std::move(lift), std::move(mask)});
    }
    keep.erase(found);
  }
  if (!keep.empty()) { throw std::invalid_argument("Retained variable outside absorbed graph"); }

  const auto [r, J] = absorbed.value_and_jacobian(x);
  const auto nold   = static_cast<Eigen::Index>(old.size());
  old.insert(old.end(), live.begin(), live.end());
  MatXd ordered(J.rows(), J.cols());
  for (Eigen::Index j = 0; j < J.cols(); ++j) { ordered.col(j) = J.col(old[static_cast<std::size_t>(j)]); }
  auto [A, b, constant, rank] = reduce(std::move(ordered), r, nold, rank_tolerance);
  if (!A.allFinite() || !b.allFinite() || !std::isfinite(constant)) {
    throw std::overflow_error("Nonfinite marginalization result");
  }
  if (!b.size()) { return {nullptr, constant, rank}; }
  column = 0;
  for (auto & a : anchors) {
    const Eigen::Index n = a.fixed.size() - a.fixed.sum();
    const auto block     = A.middleCols(column, n);
    if (a.weights.size()) {
      a.weights = (block * a.weights).eval();
      if (!a.weights.allFinite()) { throw std::overflow_error("Nonfinite lifted prior"); }
    } else {
      a.weights = block;
    }
    column += n;
  }
  return {std::make_shared<JointPrior>(std::move(anchors), std::move(b)), constant, rank};
}

}  // namespace smooth::calib
